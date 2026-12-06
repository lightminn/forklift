"""tools/ros2_dev.sh scan-a2m12 (real-scan design 1.5): the driver and the adapter in the ROS container with only
the LiDAR device and the scan socket's folder passed in; the image pins sllidar_ros2 by commit."""

import os
import re
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
PINNED = "34300099fadfc772965962dec837bf436706188f"  # Slamtec/sllidar_ros2 2024-06-17 (design 1.1)


IMAGE_ID = "sha256:" + "c" * 64
PORT = "platform-3610000.usb-usb-0:2.1:1.0"


def run_launcher(tmp_path, *args, env=None, image=True, udev_serial=True, udev_path=PORT):
    """The launcher with a fake docker that prints its arguments (and answers ``image inspect`` with an ID when the
    image is there) and a fake udevadm."""
    fake = tmp_path / "bin"
    fake.mkdir(exist_ok=True)
    inspect = f'echo {IMAGE_ID}; exit 0' if image else 'exit 1'
    (fake / "docker").write_text('#!/bin/sh\nif [ "$1" = image ] && [ "$2" = inspect ]; then ' + inspect
                                 + '; fi\nprintf "%s\\n" "$@"\n')
    (fake / "docker").chmod(0o755)
    serial = "ID_SERIAL_SHORT=0001\\n" if udev_serial else ""
    serial += f"ID_PATH={udev_path}\\n" if udev_path else ""
    (fake / "udevadm").write_text('#!/bin/sh\nprintf "ID_VENDOR_ID=10c4\\nID_MODEL_ID=ea60\\n' + serial + '"\n')
    (fake / "udevadm").chmod(0o755)
    full = {**os.environ, "PATH": f"{fake}:{os.environ['PATH']}", **(env or {})}
    return subprocess.run(["bash", str(REPO / "tools/ros2_dev.sh"), *args], env=full, capture_output=True, text=True)


def test_scan_a2m12_passes_the_device_and_the_socket_folder_only(tmp_path):
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    sock = tmp_path / "sock"
    res = run_launcher(tmp_path, "scan-a2m12", str(dev), str(sock))
    assert res.returncode == 0, res.stderr
    argv = res.stdout.splitlines()
    assert f"{dev}:{dev}" in argv and "--device" in argv
    assert "--group-add" in argv and argv[argv.index("--group-add") + 1] == str(dev.stat().st_gid)
    assert f"type=bind,src={sock},dst=/run/forklift-scan" in argv and sock.is_dir()
    cmd = argv[-1]
    assert "sllidar_node" in cmd and "serial_baudrate:=256000" in cmd and f"serial_port:={dev}" in cmd
    assert "scan:=/sensors/lidar/scan_raw" in cmd
    assert "real_scan_adapter.py --socket /run/forklift-scan/scan.sock" in cmd
    # the mode lidar.yaml names (2026-12-07 plan 2), said on the start line
    mode = yaml.safe_load((REPO / "config/real/lidar.yaml").read_text())["scan_mode"]
    assert f"scan_mode:={mode}" in cmd and f"scan mode {mode} (config/real/lidar.yaml scan_mode, sha256 " in res.stderr
    # this start's mode and the bytes it came from, beside the sockets (Codex impl r3 P2-1)
    import hashlib
    import json
    import re

    launch = json.loads((sock / "_scan_launch.json").read_text())
    run = re.search(r"forklift_run_id:=(\S+)", cmd).group(1)
    assert launch == {"run_id": run, "scan_mode": mode,
                      "lidar_sha256": hashlib.sha256((REPO / "config/real/lidar.yaml").read_bytes()).hexdigest()}
    assert "--privileged" not in argv and "--network" in argv and argv[argv.index("--network") + 1] == "bridge"


def test_scan_a2m12_refuses_a_missing_device(tmp_path):
    res = run_launcher(tmp_path, "scan-a2m12", str(tmp_path / "nope"))
    assert res.returncode != 0 and "device" in res.stderr


def test_scan_a2m12_runs_the_scan_image(tmp_path):
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    argv = run_launcher(tmp_path, "scan-a2m12", str(dev), str(tmp_path / "s")).stdout.splitlines()
    assert argv[-4] == IMAGE_ID  # the image inspected, by its ID (Codex 7a-3a round 1 P2-2), then bash -c <command>


def test_the_image_pins_sllidar_ros2_by_commit():
    text = (REPO / "deploy/ros2/Dockerfile.scan").read_text(encoding="utf-8")
    assert "FROM ${BASE_IMAGE}" in text and "ARG BASE_IMAGE=forklift/ros2-dev:jazzy" in text
    assert f"SLLIDAR_ROS2_COMMIT={PINNED}" in text
    assert re.search(r"git -C \S+ checkout --detach \"?\$\{SLLIDAR_ROS2_COMMIT\}", text)


def test_a_device_given_by_link_passes_the_real_devices_group(tmp_path):
    """Codex 7a P2-6: /dev/serial/by-id/... is a link; its own group is not the port's."""
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    link = tmp_path / "by-id-link"
    link.symlink_to(dev)
    argv = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s")).stdout.splitlines()
    assert argv[argv.index("--group-add") + 1] == str(os.stat(link).st_gid)  # followed
    assert argv[argv.index("--device") + 1] == f"{dev}:{dev}"  # the node itself (Codex ④a impl round 1 P1)


# --- 7a-3a: the run id, the source facts and the bench arguments ---

def _dev(tmp_path):
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    return dev


def test_the_sdk_source_names_its_run_and_its_source_facts(tmp_path):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SCAN_SOURCE": "sdk"})
    assert res.returncode == 0, res.stderr
    cmd = res.stdout.splitlines()[-1]
    run = re.search(r"forklift_run_id:=([0-9a-f]{16})\b", cmd).group(1)
    assert f"--run-id {run}" in cmd and f"--image-id {IMAGE_ID}" in cmd and "--usb-id 10c4:ea60:0001" in cmd
    assert "--host " in cmd and "scan_sdk_info:=/sensors/lidar/scan_sdk_info" in cmd
    assert f"id {IMAGE_ID}" in res.stderr and run in res.stderr  # the run and the image ID that ran, on record


def test_each_run_gets_its_own_id_never_read_as_a_number(tmp_path):
    """Codex 7a-3a round 1 P2-4: an all-digit id would reach the node as an integer parameter."""
    runs = set()
    for k in range(12):
        d = tmp_path / str(k)
        d.mkdir()
        cmd = run_launcher(d, "scan-a2m12", str(_dev(d)), str(d / "s")).stdout.splitlines()[-1]
        runs.add(re.search(r"forklift_run_id:=([0-9a-f]{16})\b", cmd).group(1))
    assert len(runs) == 12 and all(r[0] in "abcdef" for r in runs)


def test_the_raw_source_passes_no_source_facts(tmp_path):
    cmd = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s")).stdout.splitlines()[-1]
    assert "--source raw" in cmd and "--run-id" not in cmd and "--image-id" not in cmd


def test_no_image_refuses_the_start(tmp_path):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"), image=False)
    assert res.returncode == 2 and "no scan image" in res.stderr


def test_the_scan_image_is_the_one_lidar_yaml_names(tmp_path):
    """7a-3b: the tag comes from config/real/lidar.yaml scan_image (this machine's architecture), inspected and run
    by its ID."""
    import platform
    import sys

    sys.path.insert(0, str(REPO / "tools"))
    import scan_image

    arch = {"x86_64": "amd64", "aarch64": "arm64"}[platform.machine()]
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"))
    assert res.returncode == 0, res.stderr
    assert f"image {scan_image.configured(arch)} id {IMAGE_ID}" in res.stderr


def test_an_image_override_is_said(tmp_path):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_ROS2_SCAN_IMAGE": "forklift/ros2-scan:other"})
    assert "overridden by FORKLIFT_ROS2_SCAN_IMAGE" in res.stderr and IMAGE_ID in res.stderr


def test_the_bench_delay_and_receive_record(tmp_path):
    log = tmp_path / "rx"
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SDK_PUBLISH_DELAY_MS": "300", "FORKLIFT_SDK_RX_LOG_DIR": str(log)})
    assert res.returncode == 0, res.stderr
    argv = res.stdout.splitlines()
    assert "publish_delay_ms:=300" in argv[-1] and log.is_dir()
    k = argv.index(f"type=bind,src={log},dst=/run/forklift-sdk-log")
    assert argv[k + 1] == "--env"
    assert re.fullmatch(r"FORKLIFT_SDK_RX_LOG=/run/forklift-sdk-log/sdk_rx_[0-9a-f]{16}\.log", argv[k + 2])
    d = tmp_path / "plain"
    d.mkdir()
    plain = run_launcher(d, "scan-a2m12", str(_dev(d)), str(d / "s"))
    assert "publish_delay_ms" not in plain.stdout and "forklift-sdk-log" not in plain.stdout


def test_a_leading_zero_delay_is_read_as_decimal(tmp_path):
    """Codex 7a-3a round 1 P3-3: 0100 is 100 ms in the check, the argument and the log, never octal."""
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SDK_PUBLISH_DELAY_MS": "0999"})
    assert res.returncode == 0 and "publish_delay_ms:=999 " in res.stdout.splitlines()[-1] + " "
    assert "held 999 ms" in res.stderr


def test_a_usb_adapter_without_a_serial_is_named_by_its_port(tmp_path):
    """④a Task 2 (was Codex 7a-3a round 1 P2-3): adapters share vendor and product ids -- without a serial the
    adapter is told by its udev ID_PATH (the USB port)."""
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SCAN_SOURCE": "sdk"}, udev_serial=False)
    assert res.returncode == 0 and f"--usb-id 10c4:ea60:path={PORT}" in res.stdout.splitlines()[-1]


def test_no_serial_and_no_port_gives_no_usb_fact(tmp_path):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SCAN_SOURCE": "sdk"}, udev_serial=False, udev_path=None)
    assert res.returncode == 0 and "--usb-id" not in res.stdout and "usb unknown" in res.stderr


def test_a_by_path_device_is_named_by_its_port_even_with_a_serial(tmp_path):
    """Two adapters with the same serial: the operator names the LiDAR by its /dev/serial/by-path link, and the fact
    is the port, so another port is another source."""
    link = tmp_path / "serial" / "by-path" / "platform-usb-0:2.1:1.0-port0"
    link.parent.mkdir(parents=True)
    link.write_text("")
    res = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s"), env={"FORKLIFT_SCAN_SOURCE": "sdk"})
    assert res.returncode == 0, res.stderr
    assert f"--usb-id 10c4:ea60:path={PORT}" in res.stdout.splitlines()[-1]
    other = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s"), env={"FORKLIFT_SCAN_SOURCE": "sdk"},
                         udev_path="platform-3610000.usb-usb-0:2.2:1.0")
    assert "--usb-id 10c4:ea60:path=platform-3610000.usb-usb-0:2.2:1.0" in other.stdout.splitlines()[-1]


def test_a_by_path_link_maps_the_node_it_names_not_the_link(tmp_path):
    """Codex ④a impl round 1 P1: a by-path name holds colons, and docker's --device takes host:container[:perms], so
    the link itself is refused. The node the link names goes into --device and the driver; udev still reads the link."""
    dev = tmp_path / "ttyUSB3"
    dev.write_text("")
    link = tmp_path / "serial" / "by-path" / "platform-3610000.usb-usb-0:2.1:1.0-port0"
    link.parent.mkdir(parents=True)
    link.symlink_to(dev)
    res = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s"), env={"FORKLIFT_SCAN_SOURCE": "sdk"})
    assert res.returncode == 0, res.stderr
    argv = res.stdout.splitlines()
    assert argv[argv.index("--device") + 1] == f"{dev}:{dev}"
    assert f"serial_port:={dev} " in argv[-1] and str(link) not in argv[-1]
    assert f"--usb-id 10c4:ea60:path={PORT}" in argv[-1]


def test_a_re_enumerated_device_is_mapped_anew_on_the_next_start(tmp_path):
    """Codex ④a impl round 1 (missing test): after a USB loss the kernel may give the adapter another node; the stable
    link then names it, and the service's next start maps that node -- never the one a container held."""
    link = tmp_path / "serial" / "by-id" / "usb-Silicon_Labs_CP2102N-if00-port0"
    link.parent.mkdir(parents=True)
    first, second = tmp_path / "ttyUSB0", tmp_path / "ttyUSB1"
    for d in (first, second):
        d.write_text("")
    link.symlink_to(first)
    argv = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s")).stdout.splitlines()
    assert argv[argv.index("--device") + 1] == f"{first}:{first}"
    link.unlink()
    link.symlink_to(second)  # re-enumerated
    argv = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s")).stdout.splitlines()
    assert argv[argv.index("--device") + 1] == f"{second}:{second}" and f"serial_port:={second} " in argv[-1]


def test_udev_is_asked_about_the_same_node_docker_gets(tmp_path):
    """Codex ④a impl round 2 P2: one resolution of the link for both the udev facts and the mapping, so a link that
    moves in between cannot pair one device's facts with another's scans."""
    dev = tmp_path / "ttyUSB4"
    dev.write_text("")
    link = tmp_path / "serial" / "by-path" / "platform-usb-0:2.1:1.0-port0"
    link.parent.mkdir(parents=True)
    link.symlink_to(dev)
    run_launcher(tmp_path, "--help")  # writes the fakes
    asked = tmp_path / "udev_args"
    (tmp_path / "bin" / "udevadm").write_text(f'#!/bin/sh\necho "$@" >> {asked}\n'
                                              'printf "ID_VENDOR_ID=10c4\\nID_MODEL_ID=ea60\\nID_PATH=p-1\\n"\n')
    full = {**os.environ, "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}", "FORKLIFT_SCAN_SOURCE": "sdk"}
    res = subprocess.run(["bash", str(REPO / "tools/ros2_dev.sh"), "scan-a2m12", str(link), str(tmp_path / "s")],
                         env=full, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    assert f"--name={dev}" in asked.read_text() and str(link) not in asked.read_text()
    assert "--usb-id 10c4:ea60:path=p-1" in res.stdout.splitlines()[-1]  # still judged by-path from the link's name


def test_a_by_path_device_without_a_port_gives_no_usb_fact_not_the_serial(tmp_path):
    """Codex ④a impl round 1 P2: by-path was chosen because the serial does not tell the adapters apart, so falling
    back to it would name the wrong source."""
    link = tmp_path / "serial" / "by-path" / "platform-usb-0:2.1:1.0-port0"
    link.parent.mkdir(parents=True)
    link.write_text("")
    res = run_launcher(tmp_path, "scan-a2m12", str(link), str(tmp_path / "s"), env={"FORKLIFT_SCAN_SOURCE": "sdk"},
                       udev_path=None)
    assert res.returncode == 0 and "--usb-id" not in res.stdout and "usb unknown" in res.stderr


@pytest.mark.parametrize("bad", ["platform usb", "a/b", "x;y"])
def test_a_port_outside_the_fact_alphabet_gives_no_usb_fact(tmp_path, bad):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SCAN_SOURCE": "sdk"}, udev_serial=False, udev_path=bad)
    assert res.returncode == 0 and "--usb-id" not in res.stdout and "usb unknown" in res.stderr


def test_a_bad_bench_delay_is_refused(tmp_path):
    for bad in ("-1", "abc", "5000"):
        res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                           env={"FORKLIFT_SDK_PUBLISH_DELAY_MS": bad})
        assert res.returncode == 2 and "FORKLIFT_SDK_PUBLISH_DELAY_MS" in res.stderr


def test_a_survey_socket_adds_a_second_sdk_adapter_with_the_same_run_facts(tmp_path):
    """Real survey plan 2.1: FORKLIFT_SURVEY_SOCKET adds an sdk adapter on the same driver and run (its own node name),
    beside the floor permission's raw adapter, which stays as it was."""
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SURVEY_SOCKET": "survey.sock"})
    assert res.returncode == 0, res.stderr
    cmd = res.stdout.splitlines()[-1]
    run_id = re.search(r"forklift_run_id:=(\S+)", cmd).group(1)
    survey = cmd[cmd.index("--socket /run/forklift-scan/survey.sock"):cmd.index("__node:=real_scan_adapter_survey")]
    assert "--source sdk" in survey and f"--run-id {run_id}" in survey and f"--image-id {IMAGE_ID}" in survey
    assert "--usb-id 10c4:ea60:0001" in survey and "--host " in survey
    first = cmd[cmd.rindex("real_scan_adapter.py --socket /run/forklift-scan/scan.sock"):]
    assert "--source raw" in first and "--run-id" not in first  # the floor permission's adapter unchanged


@pytest.mark.parametrize("bad", ["../x", "a/b", "scan.sock", "-x", "a b"])
def test_a_survey_socket_that_is_not_a_plain_new_name_is_refused(tmp_path, bad):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SURVEY_SOCKET": bad})
    assert res.returncode == 2 and "FORKLIFT_SURVEY_SOCKET" in res.stderr


def test_without_a_survey_socket_one_adapter_only(tmp_path):
    cmd = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s")).stdout.splitlines()[-1]
    assert cmd.count("real_scan_adapter.py") == 1


# --- the D435i lock folder shared with the host (P3 design 2.1; Codex 5a round 1 P2-3, round 2 P2-1/P2-2) ----------
LAUNCHER_ROOT_LINE = 'lock_run_root="/run/user"'
LAUNCHER_REPO_LINE = 'repo_root="$(cd -- "${script_dir}/.." && pwd -P)"'


def run_lock_launcher(tmp_path, run_root, *args):
    """The launcher with /run/user moved to ``run_root`` by editing a copy -- the product launcher has no knob for it
    (a moved root would bind another folder at the path the host's processes still read)."""
    text = (REPO / "tools/ros2_dev.sh").read_text()
    assert text.count(LAUNCHER_ROOT_LINE) == 1 and text.count(LAUNCHER_REPO_LINE) == 1
    copy = tmp_path / "launcher" / "ros2_dev.sh"
    copy.parent.mkdir(exist_ok=True)
    copy.write_text(text.replace(LAUNCHER_ROOT_LINE, f'lock_run_root="{run_root}"')
                    .replace(LAUNCHER_REPO_LINE, f'repo_root="{REPO}"'))
    fake = tmp_path / "bin"
    run_launcher(tmp_path, "--help")  # writes the fake docker / udevadm
    full = {**os.environ, "PATH": f"{fake}:{os.environ['PATH']}"}
    full.pop("FORKLIFT_LOCK_RUN_ROOT", None)
    return subprocess.run(["bash", str(copy), *(args or ("true",))], env=full, capture_output=True, text=True)


def test_the_launchers_lock_root_is_fixed():
    text = (REPO / "tools/ros2_dev.sh").read_text()
    assert LAUNCHER_ROOT_LINE in text and "FORKLIFT_LOCK_RUN_ROOT" not in text


def test_the_launcher_binds_the_hosts_lock_folder_and_passes_its_marker(tmp_path, monkeypatch):
    run_root = tmp_path / "run-user"
    uid = os.getuid()
    (run_root / str(uid)).mkdir(parents=True)
    res = run_lock_launcher(tmp_path, run_root)
    assert res.returncode == 0, res.stderr
    argv = res.stdout.splitlines()
    lock_dir = run_root / str(uid) / "forklift-locks"
    marker = (lock_dir / ".host").read_text()

    from forklift_core.sensors import device_lock as dl

    assert marker == dl.host_id()  # the launcher and the python side name this host alike
    assert sorted(p.name for p in lock_dir.iterdir()) == [".host"]  # published whole, nothing left aside
    # the container sees the folder at the path its lock function reads, and the marker's value to check it against
    assert f"type=bind,src={lock_dir},dst=/run/user/{uid}/forklift-locks" in argv
    assert f"FORKLIFT_HOST_ID={marker}" in argv

    # the python side: a container process given that folder and that id locks the host's file
    monkeypatch.setattr(dl, "RUN_USER_ROOT", str(run_root))
    host = dl.DeviceLock("SN5").acquire()
    try:
        monkeypatch.setattr(dl, "in_container", lambda: True)
        monkeypatch.setenv("FORKLIFT_HOST_ID", marker)
        with pytest.raises(dl.CameraBusy):
            dl.DeviceLock("SN5").acquire()
        monkeypatch.setenv("FORKLIFT_HOST_ID", "another/host")
        with pytest.raises(dl.CameraLockRefused) as e:
            dl.DeviceLock("SN6").acquire()
        assert e.value.code == "camera_lock_dir_unbound"
    finally:
        host.release()


def test_an_existing_marker_from_this_host_is_kept(tmp_path):
    run_root = tmp_path / "run-user"
    lock_dir = run_root / str(os.getuid()) / "forklift-locks"
    lock_dir.mkdir(parents=True)
    run_lock_launcher(tmp_path, run_root)
    first = (lock_dir / ".host").read_text()
    argv = run_lock_launcher(tmp_path, run_root).stdout.splitlines()
    assert (lock_dir / ".host").read_text() == first and f"FORKLIFT_HOST_ID={first}" in argv


@pytest.mark.parametrize("marker", ["machine-b/boot-2", ""])
def test_a_marker_not_from_this_host_stops_the_launcher(tmp_path, marker):
    """Codex 5a round 2 P2-2: another host's (or an empty) marker is never passed on as this host's."""
    run_root = tmp_path / "run-user"
    lock_dir = run_root / str(os.getuid()) / "forklift-locks"
    lock_dir.mkdir(parents=True)
    (lock_dir / ".host").write_text(marker)
    res = run_lock_launcher(tmp_path, run_root)
    assert res.returncode == 2 and "camera_lock_dir_unbound" in res.stderr
    assert "FORKLIFT_HOST_ID" not in res.stdout and (lock_dir / ".host").read_text() == marker


# --- the image identity a D435i capture names (P3 design 2.1, 5b-2a; Codex 5b-2 plan round 1 P1-2) -----------------


def test_the_launcher_runs_the_image_by_id_and_passes_that_id(tmp_path):
    argv = run_launcher(tmp_path, "python3", "tools/real_observe.py").stdout.splitlines()
    assert argv[argv.index("python3") - 1] == IMAGE_ID  # the image inspected runs, not its tag
    assert f"FORKLIFT_IMAGE_ID={IMAGE_ID}" in argv


def test_the_scan_launcher_passes_its_image_id_too(tmp_path):
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    argv = run_launcher(tmp_path, "scan-a2m12", str(dev), str(tmp_path / "s")).stdout.splitlines()
    assert f"FORKLIFT_IMAGE_ID={IMAGE_ID}" in argv and argv[-4] == IMAGE_ID


def test_an_image_without_an_id_stops_the_launcher(tmp_path):
    res = run_launcher(tmp_path, "true", image=False)
    assert res.returncode == 2 and "no image" in res.stderr and "FORKLIFT_IMAGE_ID" not in res.stdout


def test_the_scan_launcher_inspects_its_image_once(tmp_path):
    """Codex 5b-2a review round 1 P3: the ID resolved for the scan image is the one run and passed on."""
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    run_launcher(tmp_path, "--help")  # writes the fake docker
    count = tmp_path / "inspects"
    fake = tmp_path / "bin" / "docker"
    fake.write_text('#!/bin/sh\nif [ "$1" = image ] && [ "$2" = inspect ]; then echo x >> ' + str(count)
                    + f'; echo {IMAGE_ID}; exit 0; fi\nprintf "%s\\n" "$@"\n')
    full = {**os.environ, "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}"}
    res = subprocess.run(["bash", str(REPO / "tools/ros2_dev.sh"), "scan-a2m12", str(dev), str(tmp_path / "s")],
                         env=full, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    assert count.read_text().count("x") == 1


SERVICE_RUN = "b" + "0123456789abcdef0123456789abcde"


def test_the_scan_service_run_id_reaches_the_node_both_adapters_and_the_raw_status(tmp_path):
    """④a Task 3: the wrapper decides the run id; the node stamps it, the SDK adapter checks frames against it, and
    the raw adapter writes it only into its status file (--status-run-id, never --run-id)."""
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SCAN_RUN_ID": SERVICE_RUN, "FORKLIFT_SURVEY_SOCKET": "scan_sdk.sock"})
    assert res.returncode == 0, res.stderr
    cmd = res.stdout.splitlines()[-1]
    assert f"forklift_run_id:={SERVICE_RUN}" in cmd
    survey = cmd[cmd.index("--socket /run/forklift-scan/scan_sdk.sock"):cmd.index("__node:=real_scan_adapter_survey")]
    assert f"--run-id {SERVICE_RUN}" in survey
    first = cmd[cmd.rindex("real_scan_adapter.py --socket /run/forklift-scan/scan.sock"):]
    assert f"--status-run-id {SERVICE_RUN}" in first and "--source raw" in first and " --run-id" not in first


def test_without_a_service_run_id_the_raw_status_names_the_launchers_own(tmp_path):
    cmd = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s")).stdout.splitlines()[-1]
    run = re.search(r"forklift_run_id:=([0-9a-f]{16})\b", cmd).group(1)
    assert f"--status-run-id {run}" in cmd


@pytest.mark.parametrize("bad", ["0123456789abcdef0123456789abcdef", "abc", "B" + "0" * 31, "b" + "0" * 32, "b0 1"])
def test_a_service_run_id_that_is_not_one_is_refused(tmp_path, bad):
    res = run_launcher(tmp_path, "scan-a2m12", str(_dev(tmp_path)), str(tmp_path / "s"),
                       env={"FORKLIFT_SCAN_RUN_ID": bad})
    assert res.returncode == 2 and "FORKLIFT_SCAN_RUN_ID" in res.stderr



def test_the_launch_record_never_takes_a_socket_name(tmp_path):
    """Codex implementation r4 P2-1: the record's name is one FORKLIFT_SURVEY_SOCKET refuses (a socket name starts
    with a letter or digit), so a bound receiver's path is never replaced and a receiver never finds a file there."""
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    sock = tmp_path / "sock"
    res = run_launcher(tmp_path, "scan-a2m12", str(dev), str(sock), env={"FORKLIFT_SURVEY_SOCKET": "_scan_launch.json"})
    assert res.returncode != 0 and "FORKLIFT_SURVEY_SOCKET must be a plain file name" in res.stderr
    sock.mkdir(exist_ok=True)
    (sock / "scan_launch.json").write_text("a receiver's path")  # the old record name is left alone
    res = run_launcher(tmp_path, "scan-a2m12", str(dev), str(sock))
    assert res.returncode == 0 and (sock / "scan_launch.json").read_text() == "a receiver's path"


def test_an_unwritable_launch_record_is_a_warning_not_a_stop(tmp_path):
    """Codex implementation r4 P3: one policy for both failures -- the driver starts, the record is missing."""
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    sock = tmp_path / "sock"
    sock.mkdir()
    sock.chmod(0o555)  # the record cannot be written there
    try:
        res = run_launcher(tmp_path, "scan-a2m12", str(dev), str(sock))
    finally:
        sock.chmod(0o755)
    assert res.returncode == 0, res.stderr
    assert "_scan_launch.json not written" in res.stderr and "sllidar_node" in res.stdout.splitlines()[-1]
    assert not any(p.name.startswith("._scan_launch.json.") for p in sock.iterdir())



def test_a_failed_clean_up_of_the_launch_record_is_still_only_a_warning(tmp_path):
    """Codex implementation r5 P3: mv and the temporary file's rm both failing still starts the driver."""
    dev = tmp_path / "ttyUSB9"
    dev.write_text("")
    fake = tmp_path / "bin"
    fake.mkdir()
    for tool in ("mv", "rm"):
        (fake / tool).write_text("#!/bin/sh\nexit 1\n")
        (fake / tool).chmod(0o755)
    res = run_launcher(tmp_path, "scan-a2m12", str(dev), str(tmp_path / "sock"))
    assert res.returncode == 0, res.stderr
    assert "_scan_launch.json not written" in res.stderr and "sllidar_node" in res.stdout.splitlines()[-1]
