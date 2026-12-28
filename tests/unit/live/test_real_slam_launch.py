"""The operating SLAM bridge launcher (docs/plans/2026-12-05-real-slam-bridge-launcher.md): start / close around a fake
docker CLI (``fake_docker.py``) that runs as a real process and listens like ``real_slam_bridge.serve``."""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import real_slam_launch as rsl
from forklift_core.live.real_site import SiteBundle

FAKE = Path(__file__).with_name("fake_docker.py")
REL = "ros2/src/forklift_bringup/config/slam_toolbox_real_survey.yaml"
L4_IMAGE = "sha256:" + "a" * 64
MAP_ID = "c" * 64


@pytest.fixture
def env(tmp_path, monkeypatch):
    state = tmp_path / "docker_state"
    state.mkdir()
    exe = tmp_path / "docker"
    exe.write_text(f"#!/bin/sh\nexec {sys.executable} {FAKE} \"$@\"\n")
    exe.chmod(0o755)
    monkeypatch.setenv("FAKE_DOCKER_STATE", str(state))
    monkeypatch.setenv("FAKE_DOCKER_MODE", "")
    monkeypatch.delenv("FAKE_DOCKER_IMAGE_ID", raising=False)
    root = tmp_path / "bundles"
    survey = root / "site_s1"
    params = survey / "b2" / "inputs" / REL
    params.parent.mkdir(parents=True)
    params.write_text("slam_toolbox:\n  ros__parameters:\n    resolution: 0.05\n")
    (root / "site_s1b2").mkdir()
    sha = hashlib.sha256(params.read_bytes()).hexdigest()
    report = {"kind": "site_survey/1", "ok": True, "map_id": MAP_ID, "l4": {"code_sha256": rsl.code_sha256()},
              "inputs": {"kinds": {"slam_params": REL}, "files": {REL: sha}, "bridge_image": L4_IMAGE}}
    row = {"folder": "site_s1b2", "survey_report": {"path": "site_s1/site_survey_b2.json", "sha256": "d" * 64},
           "registration_id": "e" * 32, "map_id": MAP_ID}
    site = SiteBundle(row=row, bundle=root / "site_s1b2", report=report)
    prep = SimpleNamespace(site=site, lidar=SimpleNamespace(mount=(0.12, -0.01, 0.25, 0.0)), rear_offset_m=0.3,
                           map_id=MAP_ID)
    out = tmp_path / "run_out"
    out.mkdir()
    daemon = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)  # a socket file standing for the local daemon's
    daemon.bind(str(tmp_path / "d.sock"))
    monkeypatch.setenv("DOCKER_HOST", f"unix://{tmp_path / 'd.sock'}")
    monkeypatch.setenv("DOCKER_CONTEXT", "some-remote-context")  # never consulted: every call names -H
    # the runtime_dir under a short folder: tmp_path under xdist on ws1 is long enough that
    # <tmp>/sticky/rt/slam_<12hex>/slam.sock passes the 107-byte socket limit
    short = Path(tempfile.mkdtemp(prefix="rsl", dir="/tmp"))
    runtime = short / "rt"
    yield SimpleNamespace(tmp=tmp_path, short=short, state=state, docker=str(exe), prep=prep, params=params, out=out,
                          runtime=runtime, locks=tmp_path / "locks", monkeypatch=monkeypatch,
                          endpoint=f"unix://{tmp_path / 'd.sock'}")
    daemon.close()
    shutil.rmtree(short, ignore_errors=True)


def mode(env, *names):
    env.monkeypatch.setenv("FAKE_DOCKER_MODE", ",".join(names))


def calls(env) -> list:
    f = env.state / "calls.jsonl"
    return [json.loads(x) for x in f.read_text().splitlines()] if f.is_file() else []


def start(env, **kw):
    kw.setdefault("timeout_s", 10.0)
    kw.setdefault("image", "forklift/ros2-dev:test")
    return rsl.start(env.prep, out_dir=env.out, docker=env.docker, runtime_dir=env.runtime, lock_dir=env.locks, **kw)


def session(path: str) -> None:
    c = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    c.connect(path)
    c.sendall(b"\x00\x00\x00\x00")
    end = time.monotonic() + 5.0  # a real session outlasts the bridge's accept (which unlinks the name)
    while os.path.exists(path) and time.monotonic() < end:
        time.sleep(0.01)
    c.close()


def lock_free(env) -> bool:
    fd = os.open(env.locks / rsl.LOCK_NAME, os.O_RDWR)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False
    finally:
        os.close(fd)


def label(env) -> str:
    """This test's lock label (the lock file made first: the label names the file itself)."""
    env.locks.mkdir(parents=True, exist_ok=True)
    (env.locks / rsl.LOCK_NAME).touch()
    return rsl.lock_label(env.locks / rsl.LOCK_NAME)


def left_nothing(env, launch=None) -> None:
    assert not [p for p in env.runtime.glob("slam_*")], "socket folder left"
    assert lock_free(env)


# --- the normal path ---------------------------------------------------------------------------------------------------

def test_a_session_starts_and_closes_with_the_bridge_exiting_by_itself(env):
    launch = start(env)
    assert Path(launch.socket).is_socket() and len(launch.socket) <= rsl.SOCKET_MAX
    assert launch.socket.startswith(str(env.runtime)) and launch.warnings == []
    mounted = Path(launch.body["params"]["mounted"])
    assert mounted.read_bytes() == env.params.read_bytes() and str(mounted).startswith(str(env.runtime))
    session(launch.socket)
    res = rsl.close(launch)
    assert res["ok"] is True and res["how"] == "exited" and res["exit_code"] == 0 and not res["container_left"]
    left_nothing(env)
    rec = json.loads(launch.record.read_text())
    assert rec["kind"] == rsl.KIND and rec["close"]["how"] == "exited" and rec["map_id"] == MAP_ID
    assert rec["image_id"] == L4_IMAGE and rec["params"]["sha256"] == hashlib.sha256(env.params.read_bytes()).hexdigest()
    assert rec["registration_id"] == "e" * 32
    assert rec["container_id"] == hashlib.sha256(launch.container.encode()).hexdigest()
    assert rec["clock"] == "local_daemon_same_kernel" and rec["docker_endpoint"] == env.endpoint
    assert rec["params"]["source"] == str(env.params.resolve())
    assert not mounted.exists()  # the runtime copy goes with the launch
    assert "bridge: listening" in (env.out / "slam" / "bridge_container.log").read_text()  # docker logs kept
    assert rsl.close(launch) == res  # once only


def test_the_container_command_is_the_l4_bridge_command_with_five_mounts(env):
    launch = start(env)
    params_bytes = Path(launch.body["params"]["mounted"]).read_bytes()
    session(launch.socket)
    rsl.close(launch)
    run = next(c for c in calls(env) if c[0] == "create")
    assert run[-4:-1] == [L4_IMAGE, "bash", "-c"]
    assert run[-1] == rsl.BRIDGE_SCRIPT
    for flag in ("--network", "--entrypoint"):
        assert flag in run
    assert "--cidfile" not in run  # the ID is the one create printed, checked against the daemon's listing
    assert f"{rsl.OWNER_KEY}={rsl.owner()}" in run
    assert "--rm" not in run  # the launcher keeps the log, then removes it
    cid = hashlib.sha256(launch.container.encode()).hexdigest()
    assert ["start", cid] in calls(env) and ["wait", cid] in calls(env)  # detached; watched, no attached CLI
    assert ["rm", "-f", cid] in calls(env)
    assert run[run.index("--network") + 1] == "none" and run[run.index("--entrypoint") + 1] == ""
    assert run[run.index("--label") + 1] == f"{rsl.LABEL_KEY}={label(env)}"
    mounts = {v.split(":")[1]: v for i, v in enumerate(run) if i and run[i - 1] == "-v"}
    assert set(mounts) == {"/workspace", "/bundle", "/params/slam.yaml", "/run/slam", "/out"}
    assert mounts["/bundle"].endswith(":ro") and mounts["/params/slam.yaml"].endswith(":ro")
    assert mounts["/workspace"].endswith(":ro")
    mounted = Path(mounts["/params/slam.yaml"].split(":")[0])
    assert mounted == Path(launch.body["params"]["mounted"]).resolve()  # the bytes hashed, not the source path
    assert mounted.parent.parent == env.runtime.resolve() and params_bytes == env.params.read_bytes()
    laser = next(v for i, v in enumerate(run) if i and run[i - 1] == "-e" and v.startswith("LASER="))
    values = laser.removeprefix("LASER=")
    assert values.startswith("[") and values.endswith("]")
    for v in values[1:-1].split(", "):
        assert "." in v and "e" not in v.lower()


def test_the_survey_build_uses_the_same_bridge_script_bytes():
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_survey_build as rsb

    assert rsb.L4_BRIDGE_SCRIPT is rsl.BRIDGE_SCRIPT and rsb.code_sha256 is rsl.code_sha256
    # the bytes before the move (b3be3fe2): moving the constant changed none of them (Codex launcher round 1 P3)
    raw = rsl.BRIDGE_SCRIPT.encode()
    assert len(raw) == 431
    assert hashlib.sha256(raw).hexdigest() == "641bf726d492251e2f8926d1bce642350e64900434d70c6f869bc0dcc9533602"


def test_the_laser_is_the_operating_hello_s_value(env):
    from forklift_core.live.real_run import bridge_laser_xyz_yaw

    want = bridge_laser_xyz_yaw(env.prep.lidar, env.prep.rear_offset_m)
    got = [float(v) for v in rsl.laser_list(want)[1:-1].split(", ")]
    assert got == pytest.approx(list(want), abs=1e-12)


def test_the_laser_is_the_one_the_map_was_made_with(env):
    """The LiDAR's direction set right since the survey: the bridge goes on with the map's (``real_site.map_laser``)."""
    import json

    from forklift_core.live.real_run import bridge_laser_xyz_yaw
    from forklift_core.live.real_site import map_laser

    now = rsl.laser_list(bridge_laser_xyz_yaw(env.prep.lidar, env.prep.rear_offset_m))
    path = Path(env.prep.site.bundle) / "manifest.json"
    kept = json.loads(path.read_text()) if path.exists() else {}
    for said in (None, {}, {"laser_xyz_yaw": [1.0, "x", 0.0, 0.0]}, {"laser_xyz_yaw": [0.0, 0.0, 0.0]}):  # it does not say
        path.write_text(json.dumps({**kept, "settings": said}))
        assert map_laser(env.prep.site.bundle) is None and rsl._laser(env.prep) == now  # noqa: SLF001
    path.write_text(json.dumps({**kept, "settings": {"laser_xyz_yaw": [-0.13, 0.0, 1.05, 3.0]}}))
    assert map_laser(env.prep.site.bundle) == (-0.13, 0.0, 1.05, 3.0)
    assert rsl._laser(env.prep) == rsl.laser_list((-0.13, 0.0, 1.05, 3.0)) != now  # noqa: SLF001
    assert map_laser(None) is None


def test_a_tiny_laser_value_stays_in_fixed_point():
    text = rsl.laser_list((1e-7, 0.0, 0.25, -3e-9))
    assert "e" not in text.lower() and text.count(".") == 4


def test_an_image_other_than_the_l4_one_warns_and_starts(env):
    env.monkeypatch.setenv("FAKE_DOCKER_IMAGE_ID", "sha256:" + "b" * 64)
    launch = start(env)
    assert launch.warnings == ["slam_launch:image_differs_from_l4"]
    session(launch.socket)
    assert rsl.close(launch)["ok"]


def test_a_leftover_of_this_lock_is_removed_and_another_lock_s_is_not(env):
    mine = label(env)
    (env.state / "leftover").write_text(f"real_slam_dead {mine}\nreal_slam_other {'f' * 16}\n")
    launch = start(env)
    assert "slam_launch:removed_leftover:real_slam_dead" in launch.warnings
    # another lock's (same owner): shown, never removed
    assert [w for w in launch.warnings if "real_slam_other" in w] == ["slam_launch:other_generation_leftover:real_slam_other"]
    assert "real_slam_other" in (env.state / "leftover").read_text()
    session(launch.socket)
    rsl.close(launch)


def test_a_leftover_that_will_not_go_warns_and_starts(env):
    (env.state / "leftover").write_text(f"real_slam_dead {label(env)}\n")
    mode(env, "rm_fail")
    launch = start(env)
    assert "slam_launch:leftover_left:real_slam_dead" in launch.warnings
    session(launch.socket)
    rsl.close(launch)


# --- refusals: each leaves no container, socket folder or lock ----------------------------------------------------------

def refused(env, what, **kw):
    with pytest.raises(rsl.LaunchRefused) as e:
        start(env, **kw)
    assert e.value.reason.startswith(f"slam_launch:{what}"), e.value.reason
    if what != "busy" and (env.locks / rsl.LOCK_NAME).exists():
        left_nothing(env)  # (busy: the test itself holds the lock)
    return e.value


def test_no_site_is_refused(env):
    env.prep.site = None
    refused(env, "no_site")
    assert calls(env) == []


def test_a_missing_params_copy_is_refused(env):
    env.params.unlink()
    refused(env, "params_missing")


def test_a_changed_params_copy_is_refused(env):
    env.params.write_text("changed\n")
    refused(env, "params_changed")


@pytest.mark.parametrize("rel", ["../etc/x.yaml", "/abs/x.yaml", "", None])
def test_a_params_path_out_of_the_build_is_refused(env, rel):
    env.prep.site.report["inputs"]["kinds"]["slam_params"] = rel
    refused(env, "params_unbound")


def test_a_report_path_that_is_not_a_build_report_is_refused(env):
    env.prep.site.row["survey_report"]["path"] = "site_s1/report.json"
    refused(env, "params_unbound")


def test_an_infinite_laser_is_refused(env):
    env.prep.lidar = SimpleNamespace(mount=(float("inf"), 0.0, 0.0, 0.0))
    refused(env, "laser_invalid")


def test_a_second_launch_into_the_same_output_is_refused(env):
    (env.out / "slam").mkdir()
    refused(env, "out_exists")


def test_a_socket_path_over_the_unix_limit_is_refused(env):
    env.runtime = env.tmp / ("r" * 120)
    refused(env, "socket_path_too_long")


def test_a_held_lock_is_refused_naming_its_holder(env):
    env.locks.mkdir(parents=True)
    fd = os.open(env.locks / rsl.LOCK_NAME, os.O_CREAT | os.O_RDWR, 0o600)
    os.write(fd, b"4242 other_launcher")
    fcntl.flock(fd, fcntl.LOCK_EX)
    try:
        err = refused(env, "busy")
        assert "4242 other_launcher" in err.reason
    finally:
        os.close(fd)
    assert not [c for c in calls(env) if c[0] == "create"]


def test_a_missing_image_is_refused(env):
    mode(env, "no_image")
    refused(env, "image_missing")


def test_no_docker_daemon_is_refused(env):
    mode(env, "no_daemon")
    refused(env, "docker_unavailable")


def test_no_docker_executable_is_refused(env):
    with pytest.raises(rsl.LaunchRefused) as e:
        rsl.start(env.prep, out_dir=env.out, docker=str(env.tmp / "no_docker"), runtime_dir=env.runtime,
                  lock_dir=env.locks, image="x", timeout_s=5.0)
    assert e.value.reason == "slam_launch:docker_unavailable"
    left_nothing(env)


def test_a_bridge_that_exits_before_ready_is_refused_with_its_code_and_log(env):
    mode(env, "exit_before_ready")
    err = refused(env, "bridge_exited:3")
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["refused"] == err.reason and "bundle unreadable" in rec["log_tail"]


def test_a_bridge_that_never_gets_ready_is_refused_at_the_deadline(env):
    mode(env, "never_ready")
    t0 = time.monotonic()
    refused(env, "not_ready", timeout_s=1.0)
    assert time.monotonic() - t0 < 8.0
    assert not (env.state / f"{json.loads((env.out / 'slam' / 'launch.json').read_text())['container']}.created").exists()


def test_a_stop_signal_refuses_while_waiting(env):
    mode(env, "never_ready")
    stop = threading.Event()
    threading.Timer(0.5, stop.set).start()
    refused(env, "stopped", stop=stop, timeout_s=10.0)


# --- close -------------------------------------------------------------------------------------------------------------

def test_a_bridge_that_lingers_is_stopped(env):
    mode(env, "linger")
    launch = start(env)
    session(launch.socket)
    res = rsl.close(launch, wait_s=0.5, stop_s=1.0)
    assert res["how"] == "stopped" and res["ok"] is False and res["reason"] == "stop_needed"
    assert not res["container_left"]
    left_nothing(env)


def test_a_bridge_that_ignores_sigterm_is_stopped_by_docker_s_kill(env):
    mode(env, "linger", "ignore_term")
    launch = start(env)
    session(launch.socket)
    res = rsl.close(launch, wait_s=0.3, stop_s=0.5)
    assert res["how"] == "stopped" and not res["container_left"]
    left_nothing(env)


def test_a_container_left_after_close_is_reported(env):
    mode(env, "linger", "container_stays")
    launch = start(env)
    session(launch.socket)
    res = rsl.close(launch, wait_s=0.3, stop_s=0.3)
    assert res["container_left"] is True and res["ok"] is False
    assert lock_free(env)


def test_close_without_a_session_still_cleans_up(env):
    launch = start(env)
    res = rsl.close(launch, wait_s=0.3, stop_s=0.5)
    assert res["how"] == "stopped"
    left_nothing(env)


def test_the_bridge_is_not_in_the_caller_s_process_group(env):
    launch = start(env)
    pid = int((env.state / f"{launch.container}.pid").read_text())
    assert os.getpgid(pid) != os.getpgid(0)
    session(launch.socket)
    rsl.close(launch)


def test_a_code_checkout_other_than_l4_s_warns(env):
    env.prep.site.report["l4"]["code_sha256"] = "0" * 64
    launch = start(env)
    assert launch.warnings == ["slam_launch:code_differs_from_l4"]
    session(launch.socket)
    rsl.close(launch)


def test_a_remote_docker_host_is_refused(env):
    env.monkeypatch.setenv("DOCKER_HOST", "tcp://10.0.0.5:2375")
    refused(env, "docker_remote")
    assert calls(env) == []


def test_a_params_copy_that_is_a_link_out_of_the_build_is_refused(env):
    outside = env.tmp / "elsewhere.yaml"
    outside.write_bytes(env.params.read_bytes())
    env.params.unlink()
    env.params.symlink_to(outside)
    refused(env, "params_unbound")


def test_a_params_copy_that_is_a_fifo_is_refused(env):
    env.params.unlink()
    os.mkfifo(env.params)
    refused(env, "params_missing")


def test_close_without_a_client_does_not_wait_for_an_eof(env):
    launch = start(env)
    t0 = time.monotonic()
    res = rsl.close(launch, wait_s=10.0, stop_s=0.5)
    assert res["accepted"] is False and res["how"] == "stopped" and time.monotonic() - t0 < 6.0


def test_close_reads_the_bridge_s_events(env):
    launch = start(env)
    session(launch.socket)
    (env.out / "slam" / "bridge" / "events.json").write_text(json.dumps({"failures": ["protocol: x"], "counts": {}}))
    res = rsl.close(launch)
    assert res["bridge"] == {"failures": ["protocol: x"], "counts": {}}


def test_the_default_image_follows_the_architecture():
    assert rsl.default_image(machine="aarch64").startswith("forklift/ros2-dev:jazzy-arm64")
    assert rsl.default_image(machine="x86_64") == "forklift/ros2-dev:jazzy"


def test_the_socket_length_counts_encoded_bytes(env):
    env.runtime = env.tmp / ("가" * 30)  # 90 bytes in UTF-8, 30 characters
    refused(env, "socket_path_too_long")


# --- Codex launcher round 2 ---------------------------------------------------------------------------------------------

def test_every_docker_call_names_the_local_endpoint(env):
    launch = start(env)
    session(launch.socket)
    rsl.close(launch)
    hosts = [json.loads(x) for x in (env.state / "hosts.jsonl").read_text().splitlines()]
    assert hosts and set(hosts) == {env.endpoint}  # DOCKER_CONTEXT (set in the fixture) never picks the daemon


def test_a_daemon_that_is_not_this_host_s_is_refused_before_any_removal(env):
    (env.state / "leftover").write_text(f"real_slam_live {label(env)}\n")
    mode(env, "other_host")
    refused(env, "docker_remote")
    assert [c[0] for c in calls(env)] == ["info"]
    assert "real_slam_live" in (env.state / "leftover").read_text()


def test_an_endpoint_that_is_not_a_socket_is_refused(env):
    env.monkeypatch.setenv("DOCKER_HOST", f"unix://{env.tmp / 'nothing.sock'}")
    refused(env, "docker_unavailable")
    assert calls(env) == []


def test_a_create_that_never_answers_leaves_the_container_unknown(env):
    mode(env, "create_hang")
    t0 = time.monotonic()
    refused(env, "docker_unavailable", timeout_s=1.5)
    assert time.monotonic() - t0 < 1.5 + rsl.CLEANUP_S
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is None  # it may still register: the next launch's label sweep removes it


def test_a_failed_create_is_refused_with_its_message(env):
    mode(env, "create_fail")
    err = refused(env, "docker_unavailable")
    assert "invalid mount" in err.detail
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is None  # a failed CLI does not show the daemon made nothing (round 3 P2-2)


def test_a_create_whose_cli_failed_after_the_daemon_answered_is_removed_by_its_id(env):
    mode(env, "create_fail_after")
    refused(env, "docker_unavailable")
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    cid = hashlib.sha256(rec["container"].encode()).hexdigest()
    assert ["rm", "-f", cid] in calls(env) and rec["container_left"] is False
    assert not (env.state / f"{rec['container']}.created").exists()


def test_a_stop_already_set_creates_nothing(env):
    stop = threading.Event()
    stop.set()
    refused(env, "stopped", stop=stop)
    assert not [c for c in calls(env) if c[0] == "create"]


def test_the_parameters_mounted_sit_in_a_private_runtime_folder(env):
    launch = start(env)
    mounted = Path(launch.body["params"]["mounted"])
    assert mounted.parent.stat().st_mode & 0o777 == 0o700 and mounted.stat().st_mode & 0o777 == 0o444
    assert not (env.out / "slam").stat().st_mode & 0o022
    session(launch.socket)
    rsl.close(launch)
    assert not mounted.parent.exists()


def test_a_build_folder_that_is_a_link_is_refused(env):
    real = env.tmp / "elsewhere_b2"
    (env.tmp / "bundles" / "site_s1" / "b2").rename(real)
    (env.tmp / "bundles" / "site_s1" / "b2").symlink_to(real)
    refused(env, "params_unbound")


def test_close_releases_the_lock_when_the_socket_folder_will_not_go(env, monkeypatch):
    launch = start(env)
    session(launch.socket)

    def boom(_):
        raise PermissionError("no")

    monkeypatch.setattr(rsl, "_remove_dir", boom)
    res = rsl.close(launch)
    assert res["ok"] is False and res["reason"] == "cleanup_error" and res["cleanup_errors"]
    assert lock_free(env)
    assert json.loads(launch.record.read_text())["close"]["reason"] == "cleanup_error"


def test_close_keeps_to_its_budget_with_a_container_that_will_not_stop(env):
    mode(env, "linger", "ignore_term")
    launch = start(env)
    session(launch.socket)
    t0 = time.monotonic()
    res = rsl.close(launch, wait_s=10.0, stop_s=10.0, budget_s=2.0)
    assert time.monotonic() - t0 < 2.0 + 1.0  # the budget, plus one process start-up
    assert res["ok"] is False
    assert any(c[:2] == ["rm", "-f"] for c in calls(env))  # a short budget still removes (round 3 P2-3)
    assert lock_free(env)


def test_a_watcher_that_dies_does_not_leave_the_container(env):
    mode(env, "linger")
    launch = start(env)
    session(launch.socket)
    launch.proc.kill()  # the `docker wait` process gone; the container keeps running
    res = rsl.close(launch, wait_s=1.0, stop_s=0.5)
    assert res["how"] == "watcher_lost" and res["ok"] is False and res["container_left"] is False
    assert not (env.state / f"{launch.container}.created").exists()
    left_nothing(env)


def test_a_watcher_that_dies_before_ready_is_refused(env):
    mode(env, "wait_dies", "never_ready")
    refused(env, "watcher_lost")
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is False


def test_in_a_container_leftovers_are_warned_not_removed(env, monkeypatch):
    (env.state / "leftover").write_text(f"real_slam_dead {label(env)}\n")
    monkeypatch.setattr(rsl, "in_container", lambda: True)
    launch = start(env)
    assert "slam_launch:leftover_left:real_slam_dead" in launch.warnings
    assert "real_slam_dead" in (env.state / "leftover").read_text()
    session(launch.socket)
    rsl.close(launch)


def test_the_label_names_the_lock_file_itself(env, monkeypatch):
    path = env.locks / rsl.LOCK_NAME
    a = label(env)
    real = os.stat

    def other_inode(p, *args, **kw):
        st = real(p, *args, **kw)
        return os.stat_result((st.st_mode, st.st_ino + 1, *tuple(st)[2:10]))

    monkeypatch.setattr(rsl.os, "stat", other_inode)
    assert rsl.lock_label(path) != a  # another file at the same path (another /run/user mount) labels otherwise


@pytest.mark.parametrize("t", [float("nan"), float("inf"), 0.0, -1.0])
def test_a_timeout_that_is_not_a_positive_finite_number_is_refused(env, t):
    refused(env, "timeout_invalid", timeout_s=t)
    assert calls(env) == []


# --- the check CLI (tools/real_slam_bridge.py) ------------------------------------------------------------------------

def _cli():
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_slam_bridge

    return real_slam_bridge


def test_the_cli_prints_the_socket_then_closes_when_the_client_is_done(env, capsys):
    cli = _cli()
    env.monkeypatch.setattr(cli.sp, "read_pointer", lambda root: {
        "s10a": "s", "site_record": "r", "registry": "g", "bundle_root": str(root)})
    env.monkeypatch.setattr(cli, "prepare_run", lambda paths, **kw: env.prep)
    real_start = rsl.start
    env.monkeypatch.setattr(cli.rsl, "start", lambda prep, **kw: real_start(
        prep, **{**kw, "runtime_dir": env.runtime, "lock_dir": env.locks, "image": "forklift/ros2-dev:test"}))
    out = env.tmp / "cli_out"
    box = {}
    th = threading.Thread(target=lambda: box.setdefault("rc", cli.main(
        ["--bundle-root", str(env.tmp / "bundles"), "--out", str(out), "--docker", env.docker])))
    th.start()
    deadline = time.monotonic() + 10
    sock = None
    while time.monotonic() < deadline and sock is None:
        socks = list(env.runtime.glob("slam_*/slam.sock")) if env.runtime.exists() else []
        sock = socks[0] if socks and (out / "slam" / "bridge" / "bridge_ready").exists() else None
        time.sleep(0.05)
    assert sock is not None
    session(str(sock))
    th.join(timeout=20)
    assert box.get("rc") == 0
    lines = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    assert lines[0]["ok"] is True and lines[0]["socket"] == str(sock) and lines[0]["map_id"] == MAP_ID
    assert lines[-1]["close"]["how"] == "exited" and lines[-1]["close"]["ok"] is True
    left_nothing(env)


def test_the_cli_without_a_pointer_is_an_input_refusal(env, capsys):
    cli = _cli()
    rc = cli.main(["--bundle-root", str(env.tmp / "nowhere"), "--out", str(env.tmp / "o")])
    assert rc == 2 and json.loads(capsys.readouterr().out.splitlines()[-1])["ok"] is False


@pytest.mark.parametrize("reason,code", [("slam_launch:params_missing", 2), ("slam_launch:bridge_exited:3", 4),
                                         ("slam_launch:not_ready", 4), ("slam_launch:busy:1 x", 3),
                                         ("slam_launch:image_missing", 3), ("slam_launch:docker_remote", 3),
                                         ("slam_launch:timeout_invalid", 2), ("slam_launch:watcher_lost", 4)])
def test_the_cli_exit_codes(reason, code):
    assert _cli().exit_code(reason) == code


def test_the_cli_closes_the_bridge_when_its_ready_line_cannot_be_written(env, monkeypatch):
    cli = _cli()
    monkeypatch.setattr(cli.sp, "read_pointer", lambda root: {
        "s10a": "s", "site_record": "r", "registry": "g", "bundle_root": str(root)})
    monkeypatch.setattr(cli, "prepare_run", lambda paths, **kw: env.prep)
    real_start = rsl.start
    monkeypatch.setattr(cli.rsl, "start", lambda prep, **kw: real_start(
        prep, **{**kw, "runtime_dir": env.runtime, "lock_dir": env.locks, "image": "forklift/ros2-dev:test"}))

    class Gone:
        def write(self, _):
            raise BrokenPipeError

        def flush(self):
            raise BrokenPipeError

    monkeypatch.setattr(sys, "stdout", Gone())
    rc = cli.main(["--bundle-root", str(env.tmp / "bundles"), "--out", str(env.tmp / "o2"), "--docker", env.docker])
    assert rc == 5
    assert json.loads((env.tmp / "o2" / "slam" / "launch.json").read_text())["close"] is not None
    left_nothing(env)


# --- Codex launcher round 4 ---------------------------------------------------------------------------------------------

def test_an_older_lock_generation_s_leftover_is_warned_not_removed(env):
    (env.state / "leftover").write_text("real_slam_old 0123456789abcdef\n")  # this owner, another lock label
    launch = start(env)
    assert "slam_launch:other_generation_leftover:real_slam_old" in launch.warnings
    assert "real_slam_old" in (env.state / "leftover").read_text()
    session(launch.socket)
    rsl.close(launch)


def test_leftovers_are_not_removed_when_the_lock_path_names_another_file(env, monkeypatch):
    (env.state / "leftover").write_text(f"real_slam_dead {label(env)}\n")
    real = os.stat
    lock = str(env.locks / rsl.LOCK_NAME)

    def moved(p, *args, **kw):
        st = real(p, *args, **kw)
        return os.stat_result((st.st_mode, st.st_ino + 7, *tuple(st)[2:10])) if str(p) == lock else st

    monkeypatch.setattr(rsl.os, "stat", moved)  # the path re-made after the lock was taken
    launch = start(env)
    assert "slam_launch:leftover_left:real_slam_dead" in launch.warnings
    assert "real_slam_dead" in (env.state / "leftover").read_text()
    session(launch.socket)
    rsl.close(launch)


def test_a_daemon_that_cannot_list_at_close_still_gets_the_id_removed(env):
    launch = start(env)
    session(launch.socket)
    mode(env, "ps_fail")
    res = rsl.close(launch)
    assert ["rm", "-f", launch.cid] in calls(env) and res["container_left"] is None and res["ok"] is False


def test_a_runtime_dir_others_can_write_is_refused(env):
    env.runtime.mkdir()
    env.runtime.chmod(0o777)
    refused(env, "runtime_dir")


def test_a_log_that_cannot_be_kept_does_not_stop_the_removal(env, monkeypatch):
    launch = start(env)
    session(launch.socket)
    monkeypatch.setattr(rsl, "_save_logs", lambda *a, **k: "logs:UnicodeDecodeError: x")
    res = rsl.close(launch)
    assert res["container_left"] is False and res["reason"] == "cleanup_error"
    assert "logs:UnicodeDecodeError: x" in res["cleanup_errors"]


def test_close_keeps_time_for_the_last_listing(env):
    mode(env, "linger", "ignore_term")
    launch = start(env)
    session(launch.socket)
    rsl.close(launch, wait_s=30.0, stop_s=30.0, budget_s=8.0)
    cs = calls(env)
    last_rm = max(i for i, c in enumerate(cs) if c[:2] == ["rm", "-f"])
    assert any(c[0] == "ps" for c in cs[last_rm + 1:])  # removed, then asked


# --- Codex launcher round 5 ---------------------------------------------------------------------------------------------

def test_a_log_docker_cannot_read_is_a_cleanup_error_and_the_container_still_goes(env):
    launch = start(env)
    session(launch.socket)
    mode(env, "logs_fail")
    res = rsl.close(launch)
    assert res["container_left"] is False and res["reason"] == "cleanup_error"
    assert any(e.startswith("logs:exit 1") for e in res["cleanup_errors"])
    assert "does not support reading" in launch.log.read_text()


def test_a_runtime_dir_below_a_folder_others_can_write_is_refused(env):
    shared = env.tmp / "shared"
    shared.mkdir()
    shared.chmod(0o777)  # group/other write, no sticky bit: another account could move rt away
    env.runtime = shared / "rt"
    refused(env, "runtime_dir")


def test_a_runtime_dir_below_a_sticky_folder_is_accepted(env):
    shared = env.short / "sticky"
    shared.mkdir()
    shared.chmod(0o1777)
    env.runtime = shared / "rt"
    launch = start(env)
    session(launch.socket)
    assert rsl.close(launch)["ok"]


def test_close_removes_the_verified_id_not_whatever_bears_the_name(env):
    launch = start(env)
    session(launch.socket)
    rsl.close(launch)
    rms = [c for c in calls(env) if c[:2] == ["rm", "-f"]]
    assert rms == [["rm", "-f", launch.cid]]


# --- Codex launcher round 6 ---------------------------------------------------------------------------------------------

def test_a_created_id_the_listing_does_not_confirm_is_refused_touching_neither(env):
    mode(env, "create_prints_other")
    refused(env, "docker_unavailable")
    assert not [c for c in calls(env) if c[0] in ("rm", "start", "logs")]  # whose either is, is not shown
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is None and rec["id_mismatch"]["printed"] == "e" * 64
    assert rec["id_mismatch"]["listed"] == [hashlib.sha256(rec["container"].encode()).hexdigest()]


def test_close_judges_by_the_id_even_if_the_name_changed(env):
    launch = start(env)
    session(launch.socket)
    real = rsl._listing
    env.monkeypatch.setattr(rsl, "_listing", lambda *a, **k: {
        i: ("renamed" if i == launch.cid else n) for i, n in (real(*a, **k) or {}).items()})
    mode(env, "rm_fail")  # it stays, under another name: still this launch's container
    res = rsl.close(launch)
    assert [c for c in calls(env) if c[:2] == ["rm", "-f"]] == [["rm", "-f", launch.cid]]
    assert res["container_left"] is True
    mode(env)
    rsl._docker_quiet(launch.cli, ["rm", "-f", launch.cid], 5.0)  # (the test's own cleanup)


def test_a_runtime_dir_reached_through_a_link_is_used_by_its_real_path(env):
    real = env.short / "real_rt"
    real.mkdir(mode=0o700)
    link = env.tmp / "rt_link"
    link.symlink_to(real)
    env.runtime = link
    launch = start(env)
    assert launch.socket.startswith(str(real.resolve()))
    assert Path(launch.body["params"]["mounted"]).parent.parent == real.resolve()
    session(launch.socket)
    rsl.close(launch)


def test_a_long_link_to_a_short_runtime_dir_is_accepted(env):
    real = env.short / "rt2"
    real.mkdir(mode=0o700)
    deep = env.tmp / ("l" * 100)
    deep.mkdir(mode=0o700)
    (deep / "x").symlink_to(real)
    env.runtime = deep / "x"  # the link's socket path is over the limit, the real one is not (round 7 P2)
    launch = start(env)
    assert len(os.fsencode(launch.socket)) <= rsl.SOCKET_MAX
    session(launch.socket)
    rsl.close(launch)


def test_no_listing_after_create_touches_nothing(env):
    mode(env, "ps_fail_after_create")
    refused(env, "docker_unavailable")
    assert not [c for c in calls(env) if c[0] in ("rm", "start", "logs")]  # the printed ID is not confirmed (round 8)
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is None and rec["cleanup_listing"] is None


def test_an_id_printed_by_a_failed_create_still_binds_the_cleanup(env):
    mode(env, "create_prints_other_then_fails")
    refused(env, "docker_unavailable")
    assert not [c for c in calls(env) if c[0] in ("rm", "start", "logs")]  # listed one is not the printed (round 9)
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is None and rec["id_mismatch"]["printed"] == "e" * 64


def test_the_printed_id_is_read_from_bytes_or_text():
    assert rsl._printed_id(b"x\n" + b"a" * 64 + b"\n") == "a" * 64
    assert rsl._printed_id("warning\n" + "b" * 64) == "b" * 64
    assert rsl._printed_id(None) is None and rsl._printed_id("short") is None


def test_an_id_printed_before_a_create_timeout_still_binds_the_cleanup(env):
    mode(env, "create_prints_other_then_hangs")
    refused(env, "docker_unavailable", timeout_s=1.5)
    assert not [c for c in calls(env) if c[0] in ("rm", "start", "logs")]
    rec = json.loads((env.out / "slam" / "launch.json").read_text())
    assert rec["container_left"] is None and rec["id_mismatch"]["printed"] == "e" * 64



# --- teleop console f-2: the expected site ids (plan 2026-12-07 f-2 1) ---------------------------------------------

def _cli_prep(monkeypatch, env, seen):
    cli = _cli()
    monkeypatch.setattr(cli.sp, "read_pointer", lambda root: {
        "s10a": "s", "site_record": "r", "registry": "g", "bundle_root": str(root)})

    def prep(paths, **kw):
        seen.update(kw)
        return env.prep

    monkeypatch.setattr(cli, "prepare_run", prep)
    return cli


@pytest.mark.parametrize("flag, value", [("--expect-map-id", "another_map"),
                                         ("--expect-registration-id", "another_registration")])
def test_an_expected_site_id_that_differs_refuses_before_any_docker_start(env, monkeypatch, capsys, flag, value):
    cli = _cli_prep(monkeypatch, env, {})
    monkeypatch.setattr(cli, "registration_id", lambda prep: "the_registration")
    monkeypatch.setattr(cli.rsl, "start", lambda prep, **kw: pytest.fail("the docker start must not be reached"))
    rc = cli.main(["--bundle-root", str(env.tmp / "b"), "--out", str(env.tmp / "o3"), flag, value])
    last = json.loads(capsys.readouterr().out.splitlines()[-1])
    assert rc == 2 and last["ok"] is False and last["reason"].startswith("slam_launch:site_changed")
    assert not (env.tmp / "o3").exists()


def test_expected_site_ids_that_match_go_on_to_the_launch(env, monkeypatch, capsys):
    cli = _cli_prep(monkeypatch, env, {})
    monkeypatch.setattr(cli, "registration_id", lambda prep: "the_registration")
    monkeypatch.setattr(cli.sp, "current_site_refusal", lambda *a, **kw: [])
    reached = []
    monkeypatch.setattr(cli.rsl, "start", lambda prep, **kw: reached.append(1) or (_ for _ in ()).throw(
        rsl.LaunchRefused("busy", "x")))
    cli.main(["--bundle-root", str(env.tmp / "b"), "--out", str(env.tmp / "o4"), "--expect-map-id", env.prep.map_id,
              "--expect-registration-id", "the_registration"])
    assert reached == [1]


def test_a_pointer_that_moved_while_the_site_was_prepared_refuses_before_any_docker_start(env, monkeypatch, capsys):
    """A read, B registered, A's row still in the registry: the ids match A, the current pointer does not (f-2 plan
    review r2 P2-2)."""
    cli = _cli_prep(monkeypatch, env, {})
    monkeypatch.setattr(cli, "registration_id", lambda prep: "the_registration")
    seen = {}

    def stale(paths, **kw):
        seen.update(kw)
        return ["current_site_stale:registration"]

    monkeypatch.setattr(cli.sp, "current_site_refusal", stale)
    monkeypatch.setattr(cli.rsl, "start", lambda prep, **kw: pytest.fail("the docker start must not be reached"))
    rc = cli.main(["--bundle-root", str(env.tmp / "b"), "--out", str(env.tmp / "o5"), "--expect-map-id",
                   env.prep.map_id, "--expect-registration-id", "the_registration"])
    last = json.loads(capsys.readouterr().out.splitlines()[-1])
    assert rc == 2 and last["reason"] == "slam_launch:site_changed"
    assert last["detail"] == {"current_site": ["current_site_stale:registration"]} and seen["wait_s"] == 5.0


def test_a_registration_that_completes_while_the_container_starts_is_refused_and_the_bridge_closed(env, monkeypatch,
                                                                                                   capsys):
    """f-2 impl review r1 P2-3: the current site is checked again after the docker start, before the ready line; the
    refusal comes first, the close line after it."""
    cli = _cli_prep(monkeypatch, env, {})
    monkeypatch.setattr(cli, "registration_id", lambda prep: "the_registration")
    answers = iter([[], ["current_site_stale:registration"]])
    monkeypatch.setattr(cli.sp, "current_site_refusal", lambda *a, **kw: next(answers))
    launch = SimpleNamespace(body={"map_id": env.prep.map_id}, socket="/x.sock", proc=None)
    monkeypatch.setattr(cli.rsl, "start", lambda prep, **kw: launch)
    closed = []
    monkeypatch.setattr(cli.rsl, "close", lambda la: closed.append(la) or {"ok": True, "container_left": False})
    rc = cli.main(["--bundle-root", str(env.tmp / "b"), "--out", str(env.tmp / "o6"), "--expect-map-id",
                   env.prep.map_id, "--expect-registration-id", "the_registration"])
    lines = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    assert rc == 2 and closed == [launch]
    assert lines[0]["ok"] is False and lines[0]["reason"] == "slam_launch:site_changed"
    assert lines[0]["detail"]["after_start"] is True and lines[-1]["close"]["container_left"] is False
