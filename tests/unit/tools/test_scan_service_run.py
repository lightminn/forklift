"""The scan service's wrapper (④a Task 3, tools/scan_service.py behind deploy/jetson/scan_service_run.sh): it waits
for docker, the image and the LiDAR device, starts the launcher with its own run id, and leaves (systemd starts it
again) when an adapter's status file never comes, names another run, stops being rewritten, or the raw driver stops
sending -- an SDK-only quality drop and an absent receiver are warnings, never a restart."""

import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import scan_service as ss  # noqa: E402

RUN = "c" + "0" * 31


def status(seq, run=RUN, driver=0, passed=0, senders=None):
    return {"kind": "scan_status/1", "seq": seq, "run_id": run, "driver_msgs": driver, "passed": passed,
            "senders": senders or []}


def watch(**kw):
    return ss.Watch(RUN, started=0.0, first_s=30.0, stall_s=5.0, **kw)


def test_no_status_file_within_the_first_window_is_a_restart():
    w = watch()
    assert w.judge(10.0, status(1, driver=1), None).exit is None
    assert w.judge(31.0, status(2, driver=2), None).exit == "no_status:sdk"


def test_a_status_file_of_another_run_is_a_restart():
    w = watch()
    assert w.judge(1.0, status(1, run="d" + "0" * 31), status(1)).exit == "run_id:raw"


def test_an_sdk_status_not_rewritten_is_a_restart_even_with_raw_alive():
    w = watch()
    for t, k in ((1.0, 1), (2.0, 2), (3.0, 3)):
        assert w.judge(t, status(k, driver=k), status(1, driver=1)).exit is None
    assert w.judge(6.5, status(7, driver=7), status(1, driver=1)).exit == "stalled:sdk"


def test_the_raw_driver_stopping_is_a_restart():
    w = watch()
    assert w.judge(1.0, status(1, driver=5), status(1, driver=5)).exit is None
    assert w.judge(4.0, status(4, driver=5), status(4, driver=9)).exit is None
    assert w.judge(6.5, status(6, driver=5), status(6, driver=12)).exit == "driver_stalled:raw"


def test_the_raw_driver_never_starting_is_a_restart_after_the_first_window():
    w = watch()
    assert w.judge(10.0, status(10), status(10)).exit is None
    assert w.judge(31.0, status(31), status(31)).exit == "no_driver_msgs:raw"


def test_only_the_sdk_driver_stopping_is_a_warning_not_a_restart():
    """User 2026-12-05: a drop in arrival-stamp quality (the driver stops publishing scan_sdk) is warned and recorded;
    the floor permission's raw scans go on."""
    w = watch()
    v = None
    for k in range(1, 12):
        v = w.judge(float(k), status(k, driver=10 * k), status(k, driver=min(k, 2)))
        assert v.exit is None
    assert "sdk_quality" in v.warnings
    v = w.judge(12.0, status(12, driver=120), status(12, driver=3))
    assert "sdk_quality" not in v.warnings  # it came back


def test_frames_failing_their_checks_and_no_receiver_are_shown_not_restarted():
    w = watch()
    v = None
    for k in range(1, 10):
        nobody = [{"path": "/run/forklift-scan/scan.sock", "sent": 0, "dropped": 9 * k, "last_error": "ENOENT"}]
        v = w.judge(float(k), status(k, driver=10 * k, passed=1, senders=nobody), status(k, driver=10 * k, passed=1))
        assert v.exit is None
    assert "filtering:raw" in v.warnings and "no_receiver:raw" in v.warnings


def test_no_receiver_is_recent_drops_without_sends_not_an_old_count():
    """Codex ④a impl round 1 P3: drops counted once and no longer growing (nothing offered since) are not "no
    receiver"; only drops growing while nothing is sent are."""
    w = watch()
    v = None
    old = [{"path": "/run/forklift-scan/scan.sock", "sent": 0, "dropped": 9, "last_error": "ENOENT"}]
    for k in range(1, 12):
        v = w.judge(float(k), status(k, driver=10 * k, passed=k, senders=old), status(k, driver=10 * k, passed=k))
    assert "no_receiver:raw" not in v.warnings


def test_after_the_first_file_a_missing_or_unreadable_read_is_no_progress_not_a_new_first_window():
    """Codex ④a impl round 1 P2: the first window is only until the first valid file. A read that finds nothing later
    (a replace in flight, an unreadable file) is no progress: the stall counts from the last real increase."""
    w = watch()
    assert w.judge(1.0, status(1, driver=1), status(1, driver=1)).exit is None
    assert w.judge(3.0, None, status(2, driver=2)).exit is None  # one read missed: no exit yet
    assert w.judge(4.0, status(4, driver=4), status(3, driver=3)).exit is None
    assert w.judge(9.5, None, status(9, driver=9)).exit == "stalled:raw"  # 5.5 s since raw last grew, not 30 s


def test_a_value_that_falls_or_is_not_a_count_is_no_progress_and_never_raises():
    w = watch()
    assert w.judge(1.0, status(5, driver=5), status(5, driver=5)).exit is None
    assert w.judge(3.0, status(3, driver=6), status(6, driver=6)).exit is None  # seq fell: an older writer
    bad = {**status("x", driver="many"), "passed": None, "senders": [{"sent": "a", "dropped": [1]}]}
    assert w.judge(4.0, bad, status(7, driver=7)).exit is None
    assert w.judge(6.5, status(4, driver=8), status(8, driver=8)).exit == "stalled:raw"  # 5 had been the top


def test_an_sdk_driver_that_never_starts_is_a_quality_warning_after_the_first_window():
    """Codex ④a impl round 1 P2: zero SDK messages from the start is the same quality loss as a stop."""
    w = watch()
    v = w.judge(10.0, status(10, driver=10), status(10))
    assert "sdk_quality" not in v.warnings
    v = w.judge(31.0, status(31, driver=31), status(31))
    assert v.exit is None and "sdk_quality" in v.warnings


def test_a_run_id_is_32_hex_starting_a_to_f():
    ids = {ss.new_run_id() for _ in range(20)}
    assert len(ids) == 20 and all(len(i) == 32 and i[0] in "abcdef" and int(i, 16) >= 0 for i in ids)


# --- the wrapper end to end with a fake docker and a fake launcher -------------------------------------------------
FAKE_LAUNCHER = r'''#!/usr/bin/env python3
import json, os, sys, time
dev, folder = sys.argv[2], sys.argv[3]
log = os.environ["FAKE_LOG"]
with open(log, "a") as f:
    f.write(json.dumps({"launcher": sys.argv[1:], "env": {k: os.environ.get(k) for k in (
        "FORKLIFT_DOCKER_NAME", "FORKLIFT_SCAN_SOURCE", "FORKLIFT_SURVEY_SOCKET", "FORKLIFT_SCAN_RUN_ID")}}) + "\n")
run = os.environ.get("FAKE_RUN_ID") or os.environ["FORKLIFT_SCAN_RUN_ID"]
stop_raw_after = int(os.environ.get("FAKE_RAW_DRIVER_STOP", "1000000"))
stop_sdk_after = int(os.environ.get("FAKE_SDK_DRIVER_STOP", "1000000"))
k = 0
while True:
    k += 1
    for name, drv in (("scan.sock", min(k, stop_raw_after)), ("scan_sdk.sock", min(k, stop_sdk_after))):
        p = os.path.join(folder, f"status_{name}.json")
        with open(p + ".tmp", "w") as f:
            f.write(json.dumps({"kind": "scan_status/1", "seq": k, "run_id": run, "driver_msgs": drv,
                                "passed": drv, "senders": []}))
        os.replace(p + ".tmp", p)
    time.sleep(0.1)
'''

FAKE_DOCKER = r'''#!/bin/sh
echo "docker $*" >> "$FAKE_LOG.docker"
case "$1" in
  info) [ -e "$FAKE_DOCKER_UP" ] && exit 0 || exit 1 ;;
  image) [ -e "$FAKE_IMAGE_HERE" ] && exit 0 || exit 1 ;;
  rm) [ -e "$FAKE_RM_FAIL" ] && exit 1 || exit 0 ;;
esac
exit 0
'''


@pytest.fixture
def rig(tmp_path):
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    (bin_ / "docker").write_text(FAKE_DOCKER)
    (bin_ / "docker").chmod(0o755)
    launcher = tmp_path / "launcher.py"
    launcher.write_text(FAKE_LAUNCHER)
    launcher.chmod(0o755)
    scan_dir = tmp_path / "scan"
    scan_dir.mkdir()
    for name in ("scan.sock", "scan_sdk.sock"):  # an older start's, one run id in both (Codex ④a impl r1)
        (scan_dir / f"status_{name}.json").write_text(json.dumps(status(99, run="e" + "0" * 31)))
    dev = tmp_path / "lidar"
    station = tmp_path / "station.yaml"
    station.write_text(f"lidar_device: {dev}\nscan_dir: {scan_dir}\n")
    env = {**os.environ, "PATH": f"{bin_}:{os.environ['PATH']}", "FAKE_LOG": str(tmp_path / "log"),
           "FAKE_DOCKER_UP": str(tmp_path / "docker_up"), "FAKE_IMAGE_HERE": str(tmp_path / "image_here"),
           "FAKE_RM_FAIL": str(tmp_path / "rm_fails"),
           "FORKLIFT_ROS2_SCAN_IMAGE": "forklift/ros2-scan:test"}
    return {"tmp": tmp_path, "dev": dev, "scan_dir": scan_dir, "station": station, "launcher": launcher, "env": env}


def run_wrapper(rig, *, extra_env=None, timeout=20.0, before=None):
    args = [sys.executable, str(REPO / "tools" / "scan_service.py"), "--station", str(rig["station"]),
            "--launcher", str(rig["launcher"]), "--first-s", "3", "--stall-s", "0.8", "--poll-s", "0.05",
            "--wait-s", "0.05"]
    p = subprocess.Popen(args, env={**rig["env"], **(extra_env or {})}, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True)
    if before is not None:
        before(p)
    out, err = p.communicate(timeout=timeout)
    return p.returncode, out, err


def _service_state(rig):
    try:
        return json.loads((rig["scan_dir"] / "service_status.json").read_text())
    except (OSError, ValueError):
        return None


def test_the_wrapper_waits_for_docker_the_image_and_the_device_then_restarts_on_a_raw_stall(rig):
    seen = []

    def bring_up(p):
        for flag, state in (("docker_up", "waiting:docker"), ("image_here", "waiting:image"), (None, "waiting:device")):
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                s = _service_state(rig)
                if s is not None and s["state"] == state:
                    seen.append(state)
                    break
                time.sleep(0.02)
            if flag is not None:
                (rig["tmp"] / flag).write_text("")
            else:
                rig["dev"].write_text("")

    code, _out, err = run_wrapper(rig, extra_env={"FAKE_RAW_DRIVER_STOP": "5"}, before=bring_up)
    assert seen == ["waiting:docker", "waiting:image", "waiting:device"]
    assert code == 1, err
    final = _service_state(rig)
    assert final["state"] == "exited" and final["reason"] == "driver_stalled:raw"
    # the checkout this start ran from (tools/hwday/scan_service_mode.sh, Codex impl r2 P2-2); its mode and lidar.yaml
    # hash are the launcher's scan_launch.json (r3 P2-1), not a second read here
    assert final["repo"] == str(REPO) and "lidar_sha256" not in final
    docker = (rig["tmp"] / "log.docker").read_text().splitlines()
    assert docker[0] == "docker rm -f forklift-scan"  # a container a killed wrapper left goes first
    assert docker[-1] == "docker rm -f forklift-scan"  # and on the way out
    launched = [json.loads(x) for x in (rig["tmp"] / "log").read_text().splitlines()]
    assert len(launched) == 1
    assert launched[0]["launcher"] == ["scan-a2m12", str(rig["dev"]), str(rig["scan_dir"])]
    env = launched[0]["env"]
    assert env["FORKLIFT_DOCKER_NAME"] == "forklift-scan" and env["FORKLIFT_SCAN_SOURCE"] == "raw"
    assert env["FORKLIFT_SURVEY_SOCKET"] == "scan_sdk.sock" and env["FORKLIFT_SCAN_RUN_ID"] == final["run_id"]


def test_a_stop_signal_ends_the_launcher_and_the_container_and_exits_cleanly(rig):
    (rig["tmp"] / "docker_up").write_text("")
    (rig["tmp"] / "image_here").write_text("")
    rig["dev"].write_text("")

    def stop_when_running(p):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            s = _service_state(rig)
            if s is not None and s["state"] == "running" and s.get("seen") == ["raw", "sdk"]:
                break
            time.sleep(0.02)
        p.terminate()

    code, _out, err = run_wrapper(rig, before=stop_when_running)
    assert code == 0, err
    assert _service_state(rig)["state"] == "exited" and _service_state(rig)["reason"] == "signal"
    assert (rig["tmp"] / "log.docker").read_text().splitlines()[-1] == "docker rm -f forklift-scan"
    assert not list(rig["scan_dir"].glob("status_*.json.tmp"))


def test_a_station_file_without_a_lidar_device_is_refused_by_name(rig):
    rig["station"].write_text(f"scan_dir: {rig['scan_dir']}\n")
    code, _out, err = run_wrapper(rig)
    assert code == 2 and "lidar_device" in err


def _ready(rig):
    for flag in ("docker_up", "image_here"):
        (rig["tmp"] / flag).write_text("")
    rig["dev"].write_text("")


def _until(rig, pred, p, limit=8.0):
    deadline = time.monotonic() + limit
    while time.monotonic() < deadline:
        s = _service_state(rig)
        if s is not None and pred(s):
            return s
        time.sleep(0.02)
    p.terminate()
    raise AssertionError(f"state never came: {_service_state(rig)}")


def test_the_container_and_old_files_are_removed_again_once_docker_is_up_before_the_launch(rig):
    """Codex ④a impl round 1 P2: the first ``rm -f`` may run before docker is up (it fails then); the second, once
    docker answers and just before the launch, is the one that counts."""
    def go(p):
        s = _until(rig, lambda s: s["state"] == "waiting:docker", p)
        assert s
        (rig["scan_dir"] / "status_scan.sock.json").write_text(json.dumps(status(1, run="e" + "0" * 31)))  # late
        _ready(rig)
        _until(rig, lambda s: s["state"] == "running" and s.get("seen") == ["raw", "sdk"], p)
        p.terminate()

    code, _out, err = run_wrapper(rig, before=go)
    assert code == 0, err
    docker = (rig["tmp"] / "log.docker").read_text().splitlines()
    inspect = max(i for i, x in enumerate(docker) if x.startswith("docker image inspect"))
    assert docker[inspect + 1] == "docker rm -f forklift-scan"  # after docker and the image, before the launch


def test_a_container_that_cannot_be_removed_is_recorded(rig):
    _ready(rig)
    (rig["tmp"] / "rm_fails").write_text("")
    code, _out, err = run_wrapper(rig, extra_env={"FAKE_RAW_DRIVER_STOP": "3"})
    final = _service_state(rig)
    assert code == 1 and final["reason"] == "driver_stalled:raw" and final["container_left"] is True
    assert "container" in err


def test_warnings_turning_on_are_written_to_the_journal(rig):
    _ready(rig)

    def go(p):
        _until(rig, lambda s: "sdk_quality" in (s.get("warnings") or []), p)
        p.terminate()

    code, _out, err = run_wrapper(rig, extra_env={"FAKE_SDK_DRIVER_STOP": "3"}, before=go)
    assert code == 0 and "warning on: sdk_quality" in err


def test_an_error_in_the_watch_still_ends_the_launcher_and_the_container(rig, monkeypatch, capsys):
    """Codex ④a impl round 1 P2: whatever the loop raises, the child and the container are ended and the reason kept."""
    _ready(rig)
    for k, v in rig["env"].items():
        monkeypatch.setenv(k, v)

    def boom(self, now, raw, sdk):
        raise RuntimeError("watch broke")

    monkeypatch.setattr(ss.Watch, "judge", boom)
    code = ss.main(["--station", str(rig["station"]), "--launcher", str(rig["launcher"]), "--poll-s", "0.05",
                    "--wait-s", "0.05"])
    final = _service_state(rig)
    assert code == 1 and final["state"] == "exited" and final["reason"].startswith("exception:RuntimeError")
    assert (rig["tmp"] / "log.docker").read_text().splitlines()[-1] == "docker rm -f forklift-scan"


def test_until_the_first_valid_seq_the_start_window_applies_both_ways():
    """Codex ④a impl round 2 P2: a first file with a malformed seq is not yet a start (no immediate stall), and a first
    valid file read after the window is too late."""
    w = watch()
    bad = {**status(1, driver=1), "seq": "x"}
    assert w.judge(1.0, bad, status(1, driver=1)).exit is None
    assert w.judge(10.0, bad, status(10, driver=10)).exit is None  # still waiting for raw's first valid seq
    late = watch()
    assert late.judge(30.1, status(1, driver=1), status(1, driver=1)).exit == "no_status:raw"


def test_malformed_diagnostics_never_restart_a_working_scan():
    w = watch()
    for k in range(1, 9):
        v = w.judge(float(k), {**status(k, driver=k, passed=k), "senders": 1},
                    {**status(k, driver=k, passed=k), "senders": ["x", {"sent": None}]})
        assert v.exit is None


def test_drops_with_the_receiver_alive_but_full_are_send_stalled_not_no_receiver():
    """Codex ④a impl round 2 P3: a full queue (EAGAIN) is a live receiver falling behind."""
    w = watch()
    v = None
    for k in range(1, 10):
        full = [{"path": "/run/forklift-scan/scan.sock", "sent": 5, "dropped": 9 * k, "last_error": "EAGAIN"}]
        v = w.judge(float(k), status(k, driver=10 * k, passed=k, senders=full), status(k, driver=10 * k, passed=k))
    assert "send_stalled:raw" in v.warnings and "no_receiver:raw" not in v.warnings


def test_a_stop_while_clearing_before_the_launch_never_starts_the_launcher(rig, monkeypatch):
    """Codex ④a impl round 2 P2: SIGTERM during the last removal ends the start; no launcher is started."""
    _ready(rig)
    for k, v in rig["env"].items():
        monkeypatch.setenv(k, v)
    real_clear = ss.Service._clear
    calls = []

    def clear(self):
        calls.append(1)
        if len(calls) == 2:  # the removal just before the launch
            self.stop = True
        return real_clear(self)

    started = []
    real_popen = ss.subprocess.Popen

    def popen(cmd, *a, **kw):
        if "scan-a2m12" in cmd:
            started.append(cmd)
        return real_popen(cmd, *a, **kw)

    monkeypatch.setattr(ss.Service, "_clear", clear)
    monkeypatch.setattr(ss.subprocess, "Popen", popen)
    code = ss.main(["--station", str(rig["station"]), "--launcher", str(rig["launcher"]), "--poll-s", "0.05",
                    "--wait-s", "0.05"])
    assert code == 0 and _service_state(rig)["reason"] == "signal"
    assert started == []  # the launcher never started


def test_a_journal_that_cannot_be_written_does_not_restart_the_scan(rig, monkeypatch):
    """Codex ④a impl round 2 P2: a warning line failing (stderr gone) is not a watch reason."""
    _ready(rig)
    for k, v in rig["env"].items():
        monkeypatch.setenv(k, v)
    monkeypatch.setenv("FAKE_SDK_DRIVER_STOP", "3")

    class Gone:
        def write(self, s):
            raise BrokenPipeError(32, "Broken pipe")

        def flush(self):
            raise BrokenPipeError(32, "Broken pipe")

    monkeypatch.setattr(ss.sys, "stderr", Gone())
    real_state = ss.Service.state
    seen = []

    def state(self, st, **kw):
        real_state(self, st, **kw)
        if "sdk_quality" in (kw.get("warnings") or []):
            seen.append(1)
            if len(seen) > 5:
                self.stop = True

    monkeypatch.setattr(ss.Service, "state", state)
    code = ss.main(["--station", str(rig["station"]), "--launcher", str(rig["launcher"]), "--poll-s", "0.05",
                    "--wait-s", "0.05", "--stall-s", "0.8"])
    assert code == 0 and _service_state(rig)["reason"] == "signal"


def test_adapters_publishing_an_old_run_id_after_the_launch_are_a_restart(rig):
    """Codex ④a impl round 2 P3: the files' run id is checked against this start's after the launch too."""
    _ready(rig)
    code, _out, err = run_wrapper(rig, extra_env={"FAKE_RUN_ID": "e" + "0" * 31})
    assert code == 1 and _service_state(rig)["reason"] == "run_id:raw", err



def test_an_ending_run_says_stopping_before_its_clean_up(tmp_path):
    """Codex implementation r3 P2-2: last good frame -> launcher exits -> a slow clean-up. The run's last row before
    the clean-up is "stopping", so a reader never takes the earlier "running" row as a live driver."""
    svc = object.__new__(ss.Service)
    svc.child, svc.run_id, svc.launched, svc.scan_dir = None, "a" * 32, {"repo": "/r"}, tmp_path
    rows = []
    svc.state = lambda state, **kw: rows.append(state)

    def slow_rm(*args, **kw):
        rows.append("docker rm")
        return 0
    svc._docker = slow_rm
    svc._end("launcher_exited:1", 1)
    assert rows == ["stopping", "docker rm", "exited"]


# --- the socket folder (2026-12-22: the Jetson's user services run with UMask 0002; made 0775, slam_launch refused it)
@pytest.fixture
def umask_0002():
    old = os.umask(0o002)
    yield
    os.umask(old)


def test_the_slam_launcher_takes_the_folder_the_service_made_under_the_jetsons_umask(rig, umask_0002):
    from forklift_core.live import real_slam_launch as rsl

    short = Path(tempfile.mkdtemp(prefix="scand", dir="/tmp"))  # below /tmp (sticky), as pytest's own folders may not be
    try:
        rig["station"].write_text(f"lidar_device: {rig['dev']}\nscan_dir: {short / 'forklift'}\n")
        rig["scan_dir"] = short / "forklift"

        def stop_when_waiting(p):
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and _service_state(rig) is None:
                time.sleep(0.02)
            p.terminate()

        code, _out, err = run_wrapper(rig, before=stop_when_waiting)
        assert code == 0, err
        assert stat.S_IMODE((short / "forklift").stat().st_mode) == 0o700
        assert rsl._unprivate(short / "forklift") is None
    finally:
        shutil.rmtree(short, ignore_errors=True)


@pytest.mark.parametrize("was, now", [(0o775, 0o755), (0o777, 0o755), (0o2775, 0o2755), (0o755, 0o755), (0o700, 0o700)])
def test_a_folder_that_is_there_loses_only_the_others_write(tmp_path, was, now):
    d = tmp_path / "forklift"
    d.mkdir()
    d.chmod(was)
    ss.make_scan_dir(d)
    assert stat.S_IMODE(d.stat().st_mode) == now


def test_the_folders_made_on_the_way_are_ours_alone_too(tmp_path, umask_0002):
    d = tmp_path / "forklift" / "scan"  # a station's scan_dir below the launcher's folder
    ss.make_scan_dir(d)
    assert [stat.S_IMODE(p.stat().st_mode) for p in (d, d.parent)] == [0o700, 0o700]


def test_another_accounts_folder_is_left_as_it_is(tmp_path, monkeypatch):
    d = tmp_path / "forklift"
    d.mkdir()
    d.chmod(0o775)
    monkeypatch.setattr(ss.os, "getuid", lambda: d.stat().st_uid + 1)
    ss.make_scan_dir(d)
    assert stat.S_IMODE(d.stat().st_mode) == 0o775
