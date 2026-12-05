"""The adapter's status file (④a Task 3): one JSON per adapter beside its socket, rewritten each second -- the scan
service's wrapper reads ``seq`` (the adapter alive), ``driver_msgs`` (messages from the driver topic, before any
check: the device alive) and ``run_id`` (this start's), apart from ``passed`` (frames that became scans)."""

import importlib.util
import json
from pathlib import Path

import pytest

ADAPTER = Path(__file__).resolve().parents[3] / "ros2/src/forklift_ros/forklift_ros/real_scan_adapter.py"
RUN = "a" + "0123456789abcdef0123456789abcde"
MS = 1_000_000


def _adapter():
    spec = importlib.util.spec_from_file_location("real_scan_adapter_status_under_test", ADAPTER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_status_file_names_its_socket_and_counts_driver_messages_apart_from_passed_frames(tmp_path):
    ra = _adapter()
    st = ra.StatusFile(str(tmp_path / "scan_sdk.sock"), run_id=RUN, source="sdk",
                       facts={"image_id": "sha256:" + "a" * 64, "usb": "10c4:ea60:0001", "host": "jetson"})
    assert st.path == str(tmp_path / "status_scan_sdk.sock.json")
    st.on_driver_msg(1_000 * MS)
    st.on_driver_msg(1_100 * MS)  # this one did not pass the checks
    st.on_passed(1_000 * MS)
    sender = ra.DatagramSender(str(tmp_path / "nobody.sock"))
    try:
        sender.send(b"x")  # no receiver: dropped, counted
        st.write(1_200 * MS, [sender])
    finally:
        sender.close()
    d = json.loads(Path(st.path).read_text())
    assert d["kind"] == "scan_status/1" and d["seq"] == 1 and d["run_id"] == RUN and d["source"] == "sdk"
    assert d["driver_msgs"] == 2 and d["passed"] == 1 and d["last_msg_mono_ns"] == 1_100 * MS
    assert d["facts"]["usb"] == "10c4:ea60:0001"
    assert d["senders"] == [{"path": str(tmp_path / "nobody.sock"), "sent": 0, "dropped": 1,
                             "last_error": d["senders"][0]["last_error"]}]
    assert d["senders"][0]["last_error"] in ("ENOENT", "ECONNREFUSED")
    st.write(1_300 * MS, [])
    assert json.loads(Path(st.path).read_text())["seq"] == 2
    assert [p.name for p in tmp_path.iterdir() if p.name.startswith(".")] == []  # written aside, renamed whole


def test_the_largest_gap_between_passed_frames_over_the_last_five_seconds(tmp_path):
    ra = _adapter()
    st = ra.StatusFile(str(tmp_path / "scan.sock"), run_id=RUN, source="raw")
    for t_ms in (0, 100, 200, 900, 1000):  # a 700 ms gap
        st.on_passed(t_ms * MS)
    st.write(1_000 * MS, [])
    assert json.loads(Path(st.path).read_text())["gap_max_ms_5s"] == pytest.approx(700.0)
    for t_ms in range(1_100, 7_001, 100):  # steady again: the old gap ended before the window [2 s, 7 s]
        st.on_passed(t_ms * MS)
    st.write(7_000 * MS, [])
    assert json.loads(Path(st.path).read_text())["gap_max_ms_5s"] == pytest.approx(100.0)
    st.on_passed(9_000 * MS)  # a 2 s gap that ends inside the window counts whole
    st.write(9_000 * MS, [])
    assert json.loads(Path(st.path).read_text())["gap_max_ms_5s"] == pytest.approx(2000.0)


def test_no_passed_frames_gives_no_gap(tmp_path):
    ra = _adapter()
    st = ra.StatusFile(str(tmp_path / "scan.sock"), run_id=RUN, source="raw")
    st.write(1_000 * MS, [])
    d = json.loads(Path(st.path).read_text())
    assert d["gap_max_ms_5s"] is None and d["driver_msgs"] == 0 and d["last_msg_mono_ns"] is None


@pytest.mark.parametrize("bad", ["", "abc", "A" * 32, "zz" * 8])
def test_a_status_run_id_must_be_a_run_id(tmp_path, bad):
    ra = _adapter()
    with pytest.raises(ValueError):
        ra.StatusFile(str(tmp_path / "scan.sock"), run_id=bad, source="raw")


def test_a_bench_adapter_without_a_run_id_writes_none(tmp_path):
    ra = _adapter()
    st = ra.StatusFile(str(tmp_path / "scan.sock"), run_id=None, source="raw")
    st.write(1_000 * MS, [])
    assert json.loads(Path(st.path).read_text())["run_id"] is None


def test_a_write_that_fails_is_counted_not_raised(tmp_path):
    ra = _adapter()
    st = ra.StatusFile(str(tmp_path / "gone" / "scan.sock"), run_id=RUN, source="raw")
    assert st.write(1_000 * MS, []) is False and st.write_errors == 1


def test_the_status_timer_runs_on_the_steady_clock():
    """Codex ④a impl round 1 P2: the node's default timer clock is ROS time, which a sim-time setting stops; the
    status file is the wrapper's liveness signal, so its timer is on the steady clock (rclpy create_timer(clock=))."""
    text = ADAPTER.read_text(encoding="utf-8")
    assert "Clock(clock_type=ClockType.STEADY_TIME)" in text
    line = next(x for x in text.splitlines() if "self.status.write(" in x and "create_timer" in x)
    assert "clock=steady" in line
