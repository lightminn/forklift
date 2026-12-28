"""PR 7 design 1.1 (7a-1): the observe run on the MCU model behind a pty -- DISARMs only (a session pair, the 1 s
refresh, a confirmed end DISARM), anything else queued refused before its first byte, the model never armed, the
record complete; a held device refused with nothing written; scans recorded and kept diagnostic without the SDK
first-sample time."""

import io
import json
import os
import signal
import subprocess
import sys
import time
import tty
from pathlib import Path

import numpy as np
import pytest

from forklift_core.live.executor_lock import lock_fd
from forklift_core.mcu_link.messages import Arm, Mode
from forklift_core.sensors import lidar_cfg

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import real_observe as ro  # noqa: E402
from real_mcu_link import ReconnectingLink  # noqa: E402
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build


@pytest.fixture
def model(mcu_model):  # noqa: F811
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    proc = subprocess.Popen([str(mcu_model), "--link", os.ttyname(slave)])
    yield master
    proc.send_signal(signal.SIGTERM)
    proc.wait(timeout=5)
    os.close(master)
    os.close(slave)


def _observer(master, *, scan_sock=None):
    openings = ro.Openings()
    link = ReconnectingLink("/dev/model", opener=lambda path, baud, **kw: os.dup(master), exclusive=False,
                            link_factory=openings, product_reader=lambda fd: None)
    rec = ro.Record(io.StringIO())
    lid = lidar_cfg.load_lidar_config()
    return ro.Observer(link, rec, openings=openings, scan_sock=scan_sock, lidar=lid), rec


def _rows(rec):
    return [json.loads(x) for x in rec.f.getvalue().splitlines()]


def _run(obs, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        obs.cycle()
        time.sleep(ro.CYCLE_S)


def test_the_observe_run_writes_only_disarms_and_confirms_its_end(model):
    obs, rec = _observer(model)
    _run(obs, 1.4)
    obs.host._enqueue("ARM", Arm(obs.host.state.boot_id, obs.host.state.mcu_time_us), time.monotonic_ns())  # noqa: SLF001
    _run(obs, 0.2)
    assert obs.finish()
    rows = _rows(rec)
    written = [r for r in rows if r["t"] == "written"]
    assert written and all(r["kind"] == "DISARM" for r in written)
    assert len(written) >= 3  # the session pair and at least one 1 s refresh
    assert [r["kind"] for r in rows if r["t"] == "refused"] == ["ARM"]
    states = [r for r in rows if r["t"] == "state"]
    assert states and all(r["mode"] != Mode.ARMED.name for r in states)
    assert all(r["conn"] == 1 for r in states)


def test_the_cli_refuses_a_held_device_and_writes_nothing(tmp_path, monkeypatch, capsys):
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    path = os.ttyname(slave)
    other = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    lock_fd(other, path)
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    try:
        out = tmp_path / "obs.jsonl"
        assert ro.main(["--device", path, "--out", str(out), "--seconds", "0.3"]) == 2
        assert json.loads(capsys.readouterr().out)["result"] == "refused"
        try:
            assert os.read(master, 4096) == b""
        except BlockingIOError:
            pass
        assert json.loads(out.read_text().splitlines()[-1])["result"] == "refused"
    finally:
        os.close(other)
        os.close(slave)
        os.close(master)


def test_a_held_device_refusal_gives_the_scan_socket_back(tmp_path, monkeypatch, capsys):
    """④a Task 1: the refusal returns after the scan socket was bound; the same process can bind it again."""
    from forklift_core.sensors import scan_feed as sf

    master, slave = os.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    other = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    lock_fd(other, path)
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    sock = tmp_path / "scan.sock"
    try:
        assert ro.main(["--device", path, "--out", str(tmp_path / "obs.jsonl"), "--seconds", "0.3",
                        "--scan-socket", str(sock)]) == 2
        sf.bind_socket(sock).close()
    finally:
        os.close(other)
        os.close(slave)
        os.close(master)


def test_a_record_folder_that_cannot_be_made_gives_the_scan_socket_back(tmp_path, monkeypatch):
    from forklift_core.sensors import scan_feed as sf

    (tmp_path / "file").write_text("x")
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    sock = tmp_path / "scan.sock"
    with pytest.raises(OSError):
        ro.main(["--device", "/dev/null", "--out", str(tmp_path / "file" / "obs.jsonl"), "--seconds", "0.3",
                 "--scan-socket", str(sock)])
    sf.bind_socket(sock).close()


def test_a_record_that_cannot_be_opened_in_a_made_folder_gives_the_scan_socket_back(tmp_path, monkeypatch):
    """Codex ④a impl round 1 (missing test): the folder exists, the record's open fails -- the receiver still ends."""
    from forklift_core.sensors import scan_receiver as sr

    folder = tmp_path / "ro"
    folder.mkdir()
    folder.chmod(0o500)
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    sock = tmp_path / "scan.sock"
    try:
        with pytest.raises(PermissionError):
            ro.main(["--device", "/dev/null", "--out", str(folder / "obs.jsonl"), "--seconds", "0.3",
                     "--scan-socket", str(sock)])
    finally:
        folder.chmod(0o700)
    assert not sock.exists() and sr.holder(sock) is None


def test_the_cli_refuses_an_existing_record(tmp_path, capsys, monkeypatch):
    out = tmp_path / "obs.jsonl"
    out.write_text("x\n")
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    assert ro.main(["--device", "/dev/null", "--out", str(out), "--seconds", "1"]) == 2
    assert "exists" in json.loads(capsys.readouterr().out)["why"]


def test_the_cli_records_a_complete_run_on_the_model(model, tmp_path, monkeypatch, capsys):
    path = None
    # the CLI opens a path: give it the model's master through an opener (the bench check is the rehearsal tool's)
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    monkeypatch.setattr(ro, "open_raw", lambda p, baud=None, **kw: os.dup(model))
    out = tmp_path / "obs.jsonl"
    code = ro.main(["--device", "/dev/model", "--out", str(out), "--seconds", "1.2"])
    res = json.loads(capsys.readouterr().out)
    assert code == 0 and res["complete"] and res["stopped_confirmed"], res
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert rows[0]["t"] == "header" and rows[0]["schema"] == ro.SCHEMA and rows[-1]["t"] == "end"
    assert rows[-1]["complete"] and rows[-1]["record_errors"] == 0
    assert all(r["kind"] == "DISARM" for r in rows if r["t"] == "written")
    assert path is None


def test_scans_are_recorded_and_stay_diagnostic_without_the_first_sample_time(model, tmp_path):
    sys.path.insert(0, str(REPO / "ros2" / "src" / "forklift_ros" / "forklift_ros"))
    import real_scan_adapter as ra
    from types import SimpleNamespace

    from forklift_core.sensors.scan_feed import bind_socket

    sock_path = tmp_path / "scan.sock"
    sock = bind_socket(sock_path)
    sender = ra.DatagramSender(str(sock_path))
    obs, rec = _observer(model, scan_sock=sock)
    try:
        for k in range(1, 15):
            recv, pair = ra.clock_pair()
            msg = SimpleNamespace(ranges=list(np.full(8, 2.0)), intensities=[], angle_min=-3.14,
                                  angle_increment=0.785, time_increment=0.0125, scan_time=0.1, range_min=0.1,
                                  range_max=10.0,
                                  header=SimpleNamespace(stamp=SimpleNamespace(sec=(recv + pair) // 10**9,
                                                                               nanosec=(recv + pair) % 10**9),
                                                         frame_id="laser"))
            sender.send(ra.make_frame(msg, scan_id=k, recv_mono_ns=recv, sys_minus_mono_ns=pair, gen=5))
            obs.cycle()
            time.sleep(0.01)
        scans = [r for r in _rows(rec) if r["t"] == "scan"]
        assert len(scans) == 14
        accepted = [r for r in scans if r["verdict"] is None]
        # lidar.yaml's bound is not for these frames: judged before the missing first-sample time (bundle 5a, Codex r1)
        assert accepted and all(r["layer"] == "not_arrival_stamped" and r["producer_gen"] == 5 for r in accepted)
        assert obs.counts["scans_layer_ok"] == 0
        _replay_reads(_rows(rec))
    finally:
        sender.close()
        sock.close()


def test_the_session_pair_verifies_the_delay_bound(model):
    """Codex 7a-1 P2-2: the second DISARM goes a random 1024-64512 seq step after the first is acknowledged, so the
    STATE delay bound is built (DelayBound verified, STATE rows carry a bound)."""
    obs, rec = _observer(model)
    _run(obs, 1.0)
    rows = _rows(rec)
    ready = [r for r in rows if r["t"] == "session_ready"]
    assert ready and ready[0]["verified"] is True
    seqs = [r["seq"] for r in rows if r["t"] == "written"]
    assert 1024 <= (seqs[1] - seqs[0]) % 65536 <= 64512
    assert any(r.get("delay_bound_s") is not None for r in rows if r["t"] == "state")


def test_an_acknowledgement_needs_a_step_to_the_seq_after_it_was_written():
    """Codex 7a-1 P2-1: a STATE already naming the seq before it was written (an earlier session's, or the initial
    value) is not its acknowledgement."""
    from forklift_core.mcu_link.messages import FaultFlag, McuState, RejectReason, StateFlag

    class _Link:
        link = None
        ever_connected = True

    openings = ro.Openings()
    openings.count = 1
    obs = ro.Observer(_Link(), ro.Record(io.StringIO()), openings=openings, lidar=lidar_cfg.load_lidar_config())

    def st(t, seq):
        return McuState(mcu_time_us=t, boot_id=3, arm_gen=0, last_rx_seq=seq, mode=Mode.DISARMED,
                        reject_reason=RejectReason.NONE, fault_flags=FaultFlag(0), wheel_count_left=0,
                        wheel_count_right=0, wheel_rate_left_rad_s=0.0, wheel_rate_right_rad_s=0.0, steering_rad=0.0,
                        lift_m=0.0, current_ma=(0, 0, 0, 0), duty_e4=(0, 0, 0, 0), driver_status=(0, 0, 0, 0),
                        rx_errors=0, cycle_overruns=0, flags=StateFlag(0))

    from types import SimpleNamespace

    obs._on_state(st(1, 77), 100)  # noqa: SLF001 -- the board already names 77
    obs._log("written", 200, b"", {"kind": "DISARM", "seq": 77})  # noqa: SLF001
    obs._done(77, 210)  # noqa: SLF001 -- its last byte
    obs._on_state(st(2, 77), 300)  # noqa: SLF001 -- still 77: no step
    obs.host = SimpleNamespace(state=st(2, 77))  # acknowledged() reads only the host's latest STATE
    assert not obs.acknowledged(77)
    obs._on_state(st(3, 78), 400)  # noqa: SLF001
    obs._log("written", 500, b"", {"kind": "DISARM", "seq": 79})  # noqa: SLF001
    obs._on_state(st(4, 79), 505)  # noqa: SLF001 -- a step to 79 after its first byte but before its last
    obs._done(79, 510)  # noqa: SLF001
    obs.host = SimpleNamespace(state=st(4, 79))
    assert not obs.acknowledged(79)  # Codex 7a-1 round 2 P2-1: not before the last byte
    obs._on_state(st(5, 80), 550)  # noqa: SLF001
    obs._log("written", 560, b"", {"kind": "DISARM", "seq": 81})  # noqa: SLF001
    obs._done(81, 570)  # noqa: SLF001
    obs._on_state(st(6, 81), 600)  # noqa: SLF001 -- a step to 81 after its last byte
    obs.host = SimpleNamespace(state=st(6, 81))
    assert obs.acknowledged(81)


class _QuietLink:
    """A link that is connected and receives nothing (only the observer's own bookkeeping runs)."""

    link = object()
    ever_connected = True

    def service(self, host, now_ns):
        return []


def test_an_unanswered_session_stage_starts_the_pair_again():
    """Codex 7a-1 round 2 P2-2: a stage not answered within SESSION_STAGE_S restarts with fresh seqs."""
    obs = ro.Observer(_QuietLink(), ro.Record(io.StringIO()), lidar=lidar_cfg.load_lidar_config())
    t0 = 10**12
    obs._disarms(t0)  # noqa: SLF001
    obs._disarms(t0 + int(0.6e9))  # noqa: SLF001
    rows = [json.loads(x) for x in obs.rec.f.getvalue().splitlines()]
    assert [r["stage"] for r in rows if r["t"] == "session_retry"] == ["first"]
    assert obs.counts["sessions"] == 2


def test_a_scan_gap_is_recorded_on_the_tick_it_happens():
    """Codex 7a-1 round 2 P2-4: no scan for longer than the timeout is seen without waiting for the next scan."""
    class _NoScans:
        def recv(self, n):
            raise BlockingIOError

    clock = {"t": 10**12}
    obs = ro.Observer(_QuietLink(), ro.Record(io.StringIO()), scan_sock=_NoScans(),
                      lidar=lidar_cfg.load_lidar_config(), clock=lambda: clock["t"])
    obs._last_scan_ns = clock["t"]  # noqa: SLF001 -- a scan just now
    clock["t"] += int(0.5e9)
    obs.cycle(refresh=False)
    obs.cycle(refresh=False)
    rows = [json.loads(x) for x in obs.rec.f.getvalue().splitlines()]
    gaps = [r for r in rows if r["t"] == "scan_event" and r["kind"] == "receive_gap"]
    assert len(gaps) == 1 and obs.feed.generation == 1


def test_a_complete_record_has_its_ok_marker_and_a_changed_one_does_not(model, tmp_path, monkeypatch, capsys):
    """Codex 7a-1 round 2 P2-5: a replay takes a record only with a .ok naming its sha256."""
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    monkeypatch.setattr(ro, "open_raw", lambda p, baud=None, **kw: os.dup(model))
    out = tmp_path / "obs.jsonl"
    assert ro.main(["--device", "/dev/model", "--out", str(out), "--seconds", "1.0"]) == 0
    assert (tmp_path / "obs.jsonl.ok").exists() and ro.record_complete(out)
    with open(out, "a", encoding="utf-8") as f:
        f.write('{"t": "state"}\n')
    assert not ro.record_complete(out)


def test_a_gap_that_ends_on_the_read_itself_still_opens_a_generation():
    """Codex 7a-1 round 3 P2-1: no quiet tick saw the gap; the returning scan's read opens it before its receipt
    counts as the newest."""
    class _OneFrame:
        def __init__(self):
            self.sent = False

        def recv(self, n):
            if self.sent:
                raise BlockingIOError
            self.sent = True
            return b"not a frame"

    clock = {"t": 10**12}
    obs = ro.Observer(_QuietLink(), ro.Record(io.StringIO()), scan_sock=_OneFrame(),
                      lidar=lidar_cfg.load_lidar_config(), clock=lambda: clock["t"])
    obs._last_scan_ns = clock["t"]  # noqa: SLF001
    clock["t"] += int(0.36e9)
    obs.cycle(refresh=False)
    rows = [json.loads(x) for x in obs.rec.f.getvalue().splitlines()]
    kinds = [r["kind"] for r in rows if r["t"] == "scan_event"]
    assert kinds == ["receive_gap", "receive_resumed"] and obs.feed.generation == 1


def test_the_ok_marker_never_writes_through_an_existing_tmp_path(tmp_path):
    """Codex 7a-1 round 3 P2-3: a fresh file of its own, never an existing path or a link's target."""
    rec = tmp_path / "obs.jsonl"
    rec.write_text('{"t": "end", "complete": true}\n')
    victim = tmp_path / "victim"
    victim.write_text("keep\n")
    (tmp_path / "obs.jsonl.ok.tmp").symlink_to(victim)
    ro.write_ok_marker(rec)
    assert victim.read_text() == "keep\n" and ro.record_complete(rec)


def test_the_last_line_reader_streams():
    import tempfile as tf

    with tf.NamedTemporaryFile("wb", delete=False) as f:
        f.write(b'{"t": "x"}\n' * 20000 + b'{"t": "end", "complete": true}\n')
        name = f.name
    try:
        assert ro._last_line(Path(name)) == b'{"t": "end", "complete": true}'  # noqa: SLF001
    finally:
        os.unlink(name)


def test_a_short_ok_write_never_publishes_a_marker(tmp_path, monkeypatch):
    """Codex 7a-1 round 4 P2-2."""
    rec = tmp_path / "obs.jsonl"
    rec.write_text('{"t": "end", "complete": true}\n')
    real_write = os.write
    monkeypatch.setattr(ro.os, "write", lambda fd, data: real_write(fd, data[:9]) if len(data) > 9 else 0)
    with pytest.raises(OSError):
        ro.write_ok_marker(rec)
    assert not (tmp_path / "obs.jsonl.ok").exists()
    assert [p.name for p in tmp_path.iterdir()] == ["obs.jsonl"]  # no temporary left behind


# --- 7b: the D435i accelerometer (PR 7 design 5) -------------------------------------------------------------------
class FakeImuDevice:
    """The motion module's shape (``tools/imu_record.RealSenseSource``): ``start(on_sample)`` calls back from its own
    thread -- gyro and accel, 200 Hz, a device time that follows the host clock -- until ``stop``."""

    def __init__(self, *, fail_start=False, silent=False, accel_hz=200, fail_profile=False, fail_stop=False,
                 burst_on_stop=0):
        self.fail_start, self.silent = fail_start, silent
        self.accel_hz, self.fail_profile, self.fail_stop = accel_hz, fail_profile, fail_stop
        self.burst_on_stop = burst_on_stop
        self.on_sample = None
        self.accel_sent = 0
        self.started = self.stopped = False
        self._halt = None
        self._thread = None

    def start(self, on_sample):
        import threading

        self.started = True
        self.on_sample = on_sample
        if self.fail_start:
            raise RuntimeError("motion module busy")
        self._halt = threading.Event()

        def run():
            while not self._halt.is_set():
                if not self.silent:
                    dev = (time.monotonic_ns() // 1000) % (1 << 32)
                    on_sample("g", dev, 0.0, "hardware_clock", (0.0, 0.0, 0.0))
                    on_sample("a", dev, 0.0, "hardware_clock", (0.0, -9.81, 0.0))
                    self.accel_sent += 1
                time.sleep(0.005)

        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()

    def profile_info(self):
        if self.fail_profile:
            raise OSError("usb gone while reading options")
        return {"actual": {"gyro_hz": 200, "accel_hz": self.accel_hz}, "rate_fallback": None}

    def stop(self):
        if self._halt is not None:
            self._halt.set()
            self._thread.join()
        for _ in range(self.burst_on_stop):  # samples the SDK hands over while stopping
            time.sleep(0.0001)
            self.on_sample("a", (time.monotonic_ns() // 1000) % (1 << 32), 0.0, "hardware_clock", (0.0, -9.81, 0.0))
            self.accel_sent += 1
        self.stopped = True
        if self.fail_stop:
            raise RuntimeError("stop timed out")


def _imu_bound_s():
    """The delay bound the observe run judges by: the truck's own once measured (2026-12-28), else the provisional one."""
    from forklift_core.sensors.imu_source import IMU_YAML, load_imu_source_config

    cfg = load_imu_source_config(IMU_YAML)
    return cfg.provisional_delay_bound_s if cfg.delay_bound_s is None else cfg.delay_bound_s


def _imu_cli(model, tmp_path, monkeypatch, device, *, extra=()):
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    monkeypatch.setattr(ro, "open_raw", lambda p, baud=None, **kw: os.dup(model))
    out = tmp_path / "obs.jsonl"
    code = ro.main(["--device", "/dev/model", "--out", str(out), "--seconds", "1.0", "--imu", *extra],
                   imu_factory=lambda cfg: device)
    return code, out


def test_the_imu_is_recorded_with_its_verdicts_generations_and_intervals(model, tmp_path, monkeypatch, capsys):
    dev = FakeImuDevice()
    code, out = _imu_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 0 and res["result"] == "ok" and res["complete"] and res["stopped_confirmed"], res
    assert dev.started and dev.stopped
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    head = rows[0]["imu"]
    assert head["measured"] is False and head["operating"] is False and head["interval_bound_s"] == _imu_bound_s()
    # the whole source config and its file's hash (PR 7 7r: a replay judges the samples with the same values)
    from forklift_core.sensors.imu_source import IMU_YAML, ImuSourceConfig, load_imu_source_config

    assert ImuSourceConfig(**head["config"]) == load_imu_source_config(IMU_YAML) and len(head["config_sha256"]) == 64
    _replay_reads(rows)
    # the replay's verification pass on the observe tool's own rows, in file order (Codex 7r-1 round 1 P3)
    from forklift_core.live.replay_record import _ImuVerifier

    ver = _ImuVerifier(ImuSourceConfig(**head["config"]))
    for r in rows:
        if r["t"] in ("imu", "imu_gen"):
            ver.row(r)
    ver.finish(rows[-1]["imu"]["last_generation_ns"])
    assert ver.mismatches == 0, ver.first_mismatch
    assert [r for r in rows if r["t"] == "imu_profile"][0]["actual"]["accel_hz"] == 200
    imu = [r for r in rows if r["t"] == "imu"]
    ok = [r for r in imu if r["verdict"] == "ok"]
    assert len(ok) > 50
    bound = int(round(_imu_bound_s() * 1e9))
    assert all((r["lo"], r["hi"]) == (r["host_ns"] - bound, r["host_ns"]) for r in ok)
    end = rows[-1]["imu"]
    assert end["counts"]["accepted"] == len(ok) and end["counts"]["gyro"] >= len(ok)
    assert all(r["kind"] == "DISARM" for r in rows if r["t"] == "written")


def test_no_imu_device_is_refused_before_anything_is_written(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    out = tmp_path / "obs.jsonl"

    def none(cfg):
        raise RuntimeError("no RealSense device found")

    assert ro.main(["--device", "/dev/null", "--out", str(out), "--seconds", "1", "--imu"], imu_factory=none) == 2
    assert "imu" in json.loads(capsys.readouterr().out)["why"] and not out.exists()


def test_an_imu_that_fails_to_start_still_ends_with_a_confirmed_disarm(model, tmp_path, monkeypatch, capsys):
    dev = FakeImuDevice(fail_start=True)
    code, out = _imu_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_start_failed" and res["stopped_confirmed"], res
    assert dev.stopped  # a failed start is stopped too
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert [(r["stage"], r["error"]) for r in rows if r["t"] == "imu_error"] == [
        ("start", "RuntimeError: motion module busy")]


def test_an_imu_that_sends_nothing_is_no_observed_source(model, tmp_path, monkeypatch, capsys):
    code, _ = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice(silent=True))
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "no_imu", res


# --- Codex 7b round 1 ------------------------------------------------------------------------------------------------
def test_a_profile_read_failing_after_the_start_is_recorded_and_stopped(model, tmp_path, monkeypatch, capsys):
    dev = FakeImuDevice(fail_profile=True)
    code, out = _imu_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_profile_failed" and res["stopped_confirmed"], res
    assert dev.stopped


def test_the_profile_row_says_whether_the_opened_rate_fits_the_watch(model, tmp_path, monkeypatch, capsys):
    """12 Hz opened: 83 ms period + the delay bound (30 ms or more) > the watch's 100 ms gap limit."""
    code, out = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice(accel_hz=12))
    assert code == 0, capsys.readouterr().out
    prof = [json.loads(x) for x in out.read_text().splitlines() if '"imu_profile"' in x][0]
    assert prof["fits_watch"] == {"gap_max_s": 0.1, "accel_hz": 12, "interval_bound_s": _imu_bound_s(), "ok": False}


def test_every_sample_handed_over_while_stopping_is_recorded(model, tmp_path, monkeypatch, capsys):
    """P2: 150 samples during stop (more than one 64-sample read) all reach the record before its end row -- as
    many rows as the device sent (round 2: counted on the producer side)."""
    dev = FakeImuDevice(burst_on_stop=150)
    code, out = _imu_cli(model, tmp_path, monkeypatch, dev)
    assert code == 0, capsys.readouterr().out
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert sum(1 for r in rows if r["t"] == "imu") == dev.accel_sent
    end = rows[-1]
    counts = end["imu"]["counts"]
    assert end["t"] == "end"
    assert counts["accepted"] == sum(1 for r in rows if r["t"] == "imu" and r["verdict"] == "ok")
    dropped = sum(counts[k] for k in ("missing_dev", "dup", "late", "not_newer", "bound_broken"))
    assert sum(1 for r in rows if r["t"] == "imu") == counts["accepted"] + dropped


def test_a_failed_imu_stop_leaves_the_record_incomplete(model, tmp_path, monkeypatch, capsys):
    """P2: callbacks may still run after a failed stop -- the record is not complete and gets no .ok."""
    code, out = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice(fail_stop=True))
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_stop_failed" and res["complete"] is False, res
    assert not Path(str(out) + ".ok").exists() and not ro.record_complete(out)


def _st(t, seq):
    from forklift_core.mcu_link.messages import FaultFlag, McuState, RejectReason, StateFlag

    return McuState(mcu_time_us=t, boot_id=3, arm_gen=0, last_rx_seq=seq, mode=Mode.DISARMED,
                    reject_reason=RejectReason.NONE, fault_flags=FaultFlag(0), wheel_count_left=0,
                    wheel_count_right=0, wheel_rate_left_rad_s=0.0, wheel_rate_right_rad_s=0.0, steering_rad=0.0,
                    lift_m=0.0, current_ma=(0, 0, 0, 0), duty_e4=(0, 0, 0, 0), driver_status=(0, 0, 0, 0),
                    rx_errors=0, cycle_overruns=0, flags=StateFlag(0))


class _ScriptedLink:
    """Writes every queued DISARM (recorded as written, last byte done) -- from service call ``write_from`` on, as a
    port that answered EAGAIN before -- and delivers STATEs from a script: ``script(calls, last_written_seq,
    queued_seq) -> [seq, ...]`` named by the STATEs of this service call."""

    ever_connected = True

    def __init__(self, script, write_from=1):
        self.link, self.script, self.calls, self.obs, self.t = object(), script, 0, None, 0
        self.written = []
        self.write_from = write_from

    def service(self, host, now_ns):
        self.calls += 1
        for o in list(host._outbox) if self.calls >= self.write_from else []:  # noqa: SLF001
            if o.kind == "DISARM":
                host._outbox.remove(o)  # noqa: SLF001
                seq = int(o.seq) & 0xFFFF
                self.written.append(seq)
                self.obs._log("written", now_ns, b"", {"kind": "DISARM", "seq": seq})  # noqa: SLF001
                self.obs._done(seq, now_ns)  # noqa: SLF001
        for seq in self.script(self.calls, self.written[-1] if self.written else None, host.queued_disarm_seq()):
            self.t += 1
            st = _st(self.t, seq)
            host._state = st  # noqa: SLF001
            self.obs._on_state(st, now_ns + self.t)  # noqa: SLF001
        return []


def _finishing(script, write_from=1):
    link = _ScriptedLink(script, write_from)
    openings = ro.Openings()
    openings.count = 1
    obs = ro.Observer(link, ro.Record(io.StringIO()), openings=openings, lidar=lidar_cfg.load_lidar_config())
    link.obs = obs
    return obs, link


def test_the_end_disarm_goes_out_at_once_and_two_late_states_confirm_it():
    """P1-4: the first two STATEs of the connection arrive together late in the confirm window -- the earlier seq,
    then the end DISARM's: confirmed, with one DISARM written."""
    obs, link = _finishing(lambda k, w, q: [(w - 1) & 0xFFFF, w] if k == 60 else [])
    assert obs.finish() and len(link.written) == 1


def test_a_first_state_already_naming_the_end_disarm_gets_one_more():
    """P1-4: the connection's first STATE already names the end DISARM (no step can show it): asked once more with
    a new seq, whose step confirms it."""
    obs, link = _finishing(lambda k, w, q: [w] if k >= 3 else [])
    assert obs.finish() and len(link.written) == 2 and link.written[0] != link.written[1]


# --- Codex 7b round 2 ------------------------------------------------------------------------------------------------
def test_a_reask_waits_for_the_first_end_disarm_to_be_written():
    """P2: the port answers EAGAIN at first and the first STATE already names the still queued seq -- the re-ask
    comes only once that DISARM is out, with a new seq, and confirms."""
    obs, link = _finishing(lambda k, w, q: [w if w is not None else q] if k >= 2 else [], write_from=4)
    assert obs.finish() and len(link.written) == 2 and link.written[0] != link.written[1]


def test_the_imu_waits_for_the_board_link_to_open(tmp_path, monkeypatch, capsys):
    """P2: the board is not there (open_first only schedules a retry): the D435i is never started."""
    import errno

    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)

    def missing(p, baud=None, **kw):
        raise FileNotFoundError(errno.ENOENT, "no such device", p)

    monkeypatch.setattr(ro, "open_raw", missing)
    dev = FakeImuDevice()
    out = tmp_path / "obs.jsonl"
    code = ro.main(["--device", "/dev/absent", "--out", str(out), "--seconds", "0.3", "--imu"],
                   imu_factory=lambda cfg: dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and not dev.started, res


def test_an_imu_queue_overflow_leaves_the_record_incomplete(model, tmp_path, monkeypatch, capsys):
    """P2: raw samples lost before they were recorded -- result imu_overflow, no .ok."""
    cfg = tmp_path / "imu.yaml"
    cfg.write_text((REPO / "config/real/imu.yaml").read_text().replace("queue_max: 400", "queue_max: 10"))
    code, out = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice(burst_on_stop=50),
                         extra=("--imu-config", str(cfg)))
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_overflow" and res["complete"] is False, res
    assert not Path(str(out) + ".ok").exists()


# --- Codex 7b round 3 ------------------------------------------------------------------------------------------------
def test_a_device_held_at_a_retried_first_opening_is_refused(tmp_path, monkeypatch, capsys):
    """P2: the first opening finds no device, the retry finds it held: refused, exit 2, the record incomplete."""
    import errno

    from forklift_core.live.executor_lock import DeviceBusy

    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    calls = []

    def opener(p, baud=None, **kw):
        calls.append(p)
        if len(calls) == 1:
            raise FileNotFoundError(errno.ENOENT, "no such device", p)
        raise DeviceBusy(p, {"pid": 4242, "tool": "teleop_bridge"})

    monkeypatch.setattr(ro, "open_raw", opener)
    monkeypatch.setattr(ro.ReconnectingLink, "__init__", _fast_retry(ro.ReconnectingLink.__init__))
    out = tmp_path / "obs.jsonl"
    code = ro.main(["--device", "/dev/later", "--out", str(out), "--seconds", "0.5"])
    res = json.loads(capsys.readouterr().out)
    assert code == 2 and res["result"] == "refused" and res["complete"] is False, res
    end = json.loads(out.read_text().splitlines()[-1])
    assert end["t"] == "end" and end["complete"] is False


def _fast_retry(init):
    def wrapped(self, *a, **kw):
        kw["retry_s"] = 0.05
        init(self, *a, **kw)
    return wrapped


def test_an_overflow_with_nothing_accepted_is_reported_as_the_overflow(model, tmp_path, monkeypatch, capsys):
    """P2: a quiet device sending a burst on stop: the overflow, not no_imu."""
    cfg = tmp_path / "imu.yaml"
    cfg.write_text((REPO / "config/real/imu.yaml").read_text().replace("queue_max: 400", "queue_max: 10"))
    code, out = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice(silent=True, burst_on_stop=50),
                         extra=("--imu-config", str(cfg)))
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_overflow", res


def test_an_imu_overflow_is_reported_before_a_quiet_scan_socket(model, tmp_path, monkeypatch, capsys):
    """Codex 7b round 4 P2: with a scan socket nobody sends to, the IMU's lost samples still name the result."""
    from forklift_core.sensors.scan_feed import bind_socket

    cfg = tmp_path / "imu.yaml"
    cfg.write_text((REPO / "config/real/imu.yaml").read_text().replace("queue_max: 400", "queue_max: 10"))
    sock_path = tmp_path / "scan.sock"
    bind_socket(sock_path).close()  # the name removed by its own close (④a Task 1): a socket nobody sends to
    code, out = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice(burst_on_stop=50),
                         extra=("--imu-config", str(cfg), "--scan-socket", str(sock_path)))
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_overflow", res


def test_the_record_replays_to_its_own_imu_rows_and_names_a_stopped_source(model, tmp_path, monkeypatch, capsys):
    """Codex 7b round 5: the observe record's imu rows come back from replay (its last generation call included),
    and the end row and the summary name why the source stopped."""
    from forklift_core.sensors.imu_source import load_imu_source_config, replay

    code, out = _imu_cli(model, tmp_path, monkeypatch, FakeImuDevice())
    res = json.loads(capsys.readouterr().out)
    assert code == 0 and "imu_stopped" in res, res
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    again = replay(load_imu_source_config(), rows).drain_rows()
    assert again == [r for r in rows if r["t"] in ("imu", "imu_gen")]
    assert "stopped" in rows[-1]["imu"] and rows[-1]["imu"]["last_generation_ns"] is not None


def _replay_reads(rows):
    """PR 7 7r plan 5: every row kind the replay reads carries the keys it reads -- here in the observe tool's real
    output, and in the tests' synthetic writer (tests/unit/live/test_replay_sources.py checks the writer the same way)."""
    from forklift_core.live.replay_record import READS

    seen = set()
    for r in rows:
        want = READS.get(r.get("t"))
        if want is not None:
            assert want <= set(r), (r["t"], want - set(r))
            seen.add(r["t"])
    assert seen  # the run wrote rows the replay reads


def test_the_slam_header_carries_what_the_replay_reads():
    """The observe tool's slam_header (written only with a live bridge): its keys, read from the source."""
    import inspect
    import re

    from forklift_core.live.replay_record import READS

    src = inspect.getsource(ro._slam_start)
    keys = set(re.findall(r'"([a-z_]+)":', src[src.index('"t": "slam_header"'):]))
    assert READS["slam_header"] - {"t"} <= keys


# --- 7e-1: the D435i depth stream (PR 7 docs/plans/2026-11-26-7e-depth-pocket-check.md 1, 4) -------------------------
DEPTH_INTR = {"serial": "fake-123", "firmware": "5.16.0", "stream": "depth", "width": 640, "height": 480,
              "fx": 388.81, "fy": 388.81, "ppx": 320.5, "ppy": 240.25, "model": "brown_conrady", "coeffs": [0.0] * 5}


def depth_pattern(k):
    """A frame whose pixels say which frame it is (and hold the boundary values)."""
    import numpy as np

    z = np.full((480, 640), 1000 + k, dtype=np.uint16)
    z[0, 0], z[0, 1], z[-1, -1] = 0, 65535, k % 65536
    return z


class FakeDepthDevice(FakeImuDevice):
    """``tools/depth_device.RealSenseDepthSource``'s shape: one device, the motion module (``motion``) and the depth
    stream (15 Hz, a device time that follows the host clock) from their own threads. ``settings_mismatch``: the
    start raises as a read-back difference does; ``lose_after``: the device reported removed after that many depth
    frames; ``burst``: that many frames handed over at once (an overflow of the 8-frame queue)."""

    def __init__(self, *, motion=False, settings_mismatch=False, lose_after=None, burst=0, fail_depth=False):
        super().__init__(silent=not motion)
        self.motion = motion
        self.settings_mismatch, self.lose_after, self.burst, self.fail_depth = settings_mismatch, lose_after, burst, \
            fail_depth
        self.depth_sent = 0
        self._dthread = None

    def start(self, on_sample=None, on_depth=None, on_lost=None):
        import threading

        if self.motion:
            super().start(on_sample)
        else:
            self.started = True
        if self.fail_depth:
            raise RuntimeError("depth sensor busy")
        if self.settings_mismatch:
            from depth_device import DepthSettingsMismatch

            raise DepthSettingsMismatch("depth options read back differently: {'emitter_enabled': ...}")
        self._dhalt = threading.Event()

        def send(k):
            now = time.monotonic_ns()
            on_depth(k, now / 1e6, "hardware_clock", {"frame_timestamp": now // 1000}, 0.001, dict(DEPTH_INTR),
                     depth_pattern(k))

        def run():
            for k in range(self.burst):
                send(k)
                self.depth_sent += 1
            while not self._dhalt.is_set():
                send(self.depth_sent)
                self.depth_sent += 1
                if self.lose_after is not None and self.depth_sent == self.lose_after:
                    on_lost("device_removed")
                time.sleep(1 / 15)

        self._dthread = threading.Thread(target=run, daemon=True)
        self._dthread.start()

    def depth_profile_info(self):
        from forklift_core.sensors.depth_cfg import calib_id

        return {"actual": {"width": 640, "height": 480, "fps": 15}, "intrinsics": dict(DEPTH_INTR),
                "calib_id": calib_id(DEPTH_INTR), "depth_scale": 0.001, "options": {}, "settings_sha256": "0" * 64,
                "callback_errors": 0}

    def stop(self):
        if self._dthread is not None:
            self._dhalt.set()
            self._dthread.join()
        if self.motion:
            super().stop()
        self.stopped = True


def _depth_cli(model, tmp_path, monkeypatch, device, *, extra=(), seconds="1.0"):
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    monkeypatch.setattr(ro, "open_raw", lambda p, baud=None, **kw: os.dup(model))
    out = tmp_path / "obs.jsonl"
    code = ro.main(["--device", "/dev/model", "--out", str(out), "--seconds", seconds, "--depth", *extra],
                   device_factory=lambda imu_cfg, depth_cfg: device)
    return code, out


def test_depth_frames_are_recorded_with_their_verdicts_and_pixels_kept_byte_for_byte(model, tmp_path, monkeypatch,
                                                                                    capsys):
    from forklift_core.sensors.depth_cfg import calib_id, frame_sha256
    from forklift_core.sensors.depth_record import read_side_file

    dev = FakeDepthDevice()
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 0 and res["result"] == "ok" and res["complete"] and res["stopped_confirmed"], res
    assert (tmp_path / "obs.jsonl.ok").exists() and dev.stopped
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    head = rows[0]["depth"]
    assert head["measured"] is False and head["operating"] is False and head["folder"] == "obs.jsonl.depth"
    [prof] = [r for r in rows if r["t"] == "depth_profile"]
    assert prof["calib_id"] == calib_id(DEPTH_INTR)
    depth = [r for r in rows if r["t"] == "depth"]
    files = {r["name"]: r for r in rows if r["t"] == "depth_file"}
    assert len(depth) > 8 and sum(f["frames"] for f in files.values()) == len(depth) == rows[-1]["depth"]["frames"]
    assert all(r["verdict"] == "ok" and r["calib_id"] == prof["calib_id"] and r["shape"] == [480, 640] for r in depth)
    bound = int(round(head["interval_bound_s"] * 1e9))
    assert all((r["lo"], r["hi"]) == (r["host_ns"] - bound, r["host_ns"]) for r in depth)
    # the round trip: every recorded frame read back from its side file equals what the device handed over
    loaded = {n: read_side_file(tmp_path / "obs.jsonl.depth" / n, f["sha256"])[0] for n, f in files.items()}
    for r in depth:
        z = loaded[r["npz"]][r["key"]]
        assert z.dtype.name == "uint16" and frame_sha256(z) == r["sha256"]
        assert z.tobytes() == depth_pattern(r["frame_number"]).astype("<u2").tobytes()
    assert rows[-1]["depth"]["stopped"] is None and rows[-1]["depth"]["record_failed"] is None
    budget = rows[-1]["depth"]["budget"]
    assert budget["provisional"] and budget["max_state_gap_s"] > 0 and budget["ok"] in (True, False)
    # the replay's verification pass on the observe tool's own rows and side files (plan 4.2)
    from forklift_core.live.replay_record import DEPTH_KINDS, _DepthVerifier

    _replay_reads(rows)
    ver = _DepthVerifier(head)
    for r in rows:
        if r["t"] in DEPTH_KINDS:
            ver.row(r)
    pins, counts = ver.finish(out, rows[-1]["depth"])
    assert counts["depth_frames_verified"] == len(depth) and set(pins) == set(files)


def test_one_device_records_the_imu_and_the_depth_together(model, tmp_path, monkeypatch, capsys):
    dev = FakeDepthDevice(motion=True)
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev, extra=("--imu",))
    res = json.loads(capsys.readouterr().out)
    assert code == 0 and res["complete"], res
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert [r for r in rows if r["t"] == "imu" and r["verdict"] == "ok"] and [r for r in rows if r["t"] == "depth"]
    assert [r for r in rows if r["t"] == "imu_profile"] and [r for r in rows if r["t"] == "depth_profile"]


def test_a_side_folder_already_there_or_too_little_space_is_refused_before_anything_is_written(model, tmp_path,
                                                                                            monkeypatch, capsys):
    (tmp_path / "obs.jsonl.depth").mkdir()
    code, out = _depth_cli(model, tmp_path, monkeypatch, FakeDepthDevice())
    assert code == 2 and "exists" in json.loads(capsys.readouterr().out)["why"] and not out.exists()
    (tmp_path / "obs.jsonl.depth").rmdir()
    monkeypatch.setattr(ro.shutil, "disk_usage", lambda p: type("u", (), {"free": 10**6})())
    code, out = _depth_cli(model, tmp_path, monkeypatch, FakeDepthDevice())
    assert code == 2 and "GB needed" in json.loads(capsys.readouterr().out)["why"] and not out.exists()


def test_settings_read_back_differently_refuse_the_start_and_still_end_with_a_confirmed_disarm(model, tmp_path,
                                                                                              monkeypatch, capsys):
    dev = FakeDepthDevice(settings_mismatch=True)
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "depth_settings_failed" and res["stopped_confirmed"], res
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert [r for r in rows if r["t"] == "depth_error"][0]["stage"] == "settings" and dev.stopped


def test_a_start_error_records_the_failed_cleanup_that_rode_with_it(model, tmp_path, monkeypatch, capsys):
    """Codex 5b-1 round 2 P2-2: the start's cleanup failure (a note on the start error) reaches the record."""
    from depth_device import add_note

    class Stuck(FakeDepthDevice):
        def start(self, on_sample=None, on_depth=None, on_lost=None):
            self.started = True
            exc = RuntimeError("depth sensor busy")
            add_note(exc, "camera_close_failed: stereo stuck")
            raise exc

    code, out = _depth_cli(model, tmp_path, monkeypatch, Stuck())
    capsys.readouterr()
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    err = [r for r in rows if r["t"] == "depth_error"][0]
    assert err["stage"] == "start" and "depth sensor busy" in err["error"]
    assert "camera_close_failed: stereo stuck" in err["error"]


def test_a_settings_refusal_records_the_failed_cleanup_too(model, tmp_path, monkeypatch, capsys):
    """Codex 5b-1 round 3 P3: the settings branch keeps the note as the general start branch does."""
    from depth_device import DepthSettingsMismatch, add_note

    class Mismatch(FakeDepthDevice):
        def start(self, on_sample=None, on_depth=None, on_lost=None):
            self.started = True
            exc = DepthSettingsMismatch("depth options read back differently: {'emitter_enabled': ...}")
            add_note(exc, "camera_close_failed: stereo stuck")
            raise exc

    code, out = _depth_cli(model, tmp_path, monkeypatch, Mismatch())
    capsys.readouterr()
    err = [json.loads(x) for x in out.read_text().splitlines() if '"depth_error"' in x][0]
    assert err["stage"] == "settings" and err["error"].startswith("depth options read back differently")
    assert "camera_close_failed: stereo stuck" in err["error"]


def test_a_device_loss_reaches_both_sources(model, tmp_path, monkeypatch, capsys):
    dev = FakeDepthDevice(motion=True, lose_after=5)
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev, extra=("--imu",))
    res = json.loads(capsys.readouterr().out)
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert any(r["t"] == "depth_gen" and r["why"] == "lost:device_removed" for r in rows)
    assert any(r["t"] == "imu_gen" and str(r["why"]).startswith("lost:device_removed") for r in rows)
    assert res["depth_stopped"] == "lost:device_removed" and res["imu_stopped"]


def test_raw_depth_frames_lost_before_they_were_recorded_leave_the_record_incomplete(model, tmp_path, monkeypatch,
                                                                                   capsys):
    dev = FakeDepthDevice(burst=40)
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "depth_overflow" and not res["complete"], res
    assert not (tmp_path / "obs.jsonl.ok").exists()
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert rows[-1]["complete"] is False and rows[-1]["depth"]["overflow"] > 0


def test_frames_the_callback_could_not_copy_leave_the_record_incomplete(model, tmp_path, monkeypatch, capsys):
    """Codex 7e-1 round 1 P2-1: the device's callback error count, read after it stopped, is raw frames lost."""
    dev = FakeDepthDevice()
    dev.depth_cb_errors = 2
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev)
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and not res["complete"] and not (tmp_path / "obs.jsonl.ok").exists(), res
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert rows[-1]["depth"]["callback_errors"] == 2 and rows[-1]["complete"] is False


def test_a_last_side_file_that_fails_at_the_end_leaves_no_ok_marker(model, tmp_path, monkeypatch, capsys):
    """Codex 7e-1 round 1 P3-2: the recorder's failure at close reaches the CLI's completeness."""
    from forklift_core.sensors import depth_record

    real_close = depth_record.DepthRecorder.close

    def failing_close(self):
        self.failed = "depth_0000.npz: OSError: disk full"
        return real_close(self)

    monkeypatch.setattr(depth_record.DepthRecorder, "close", failing_close)
    code, out = _depth_cli(model, tmp_path, monkeypatch, FakeDepthDevice())
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "depth_record_failed" and not res["complete"], res
    assert not (tmp_path / "obs.jsonl.ok").exists()


def test_the_imu_goes_on_while_depth_frames_are_slow_to_write(model, tmp_path, monkeypatch, capsys):
    """Codex 7e-1 round 1 P3-2: the depth side files slowed down; the IMU callback is never held up by them (its
    samples keep coming at 200 Hz from their own thread)."""
    from forklift_core.sensors import depth_record

    real_add = depth_record.DepthRecorder.add

    def slow_add(self, z):
        time.sleep(0.02)
        return real_add(self, z)

    monkeypatch.setattr(depth_record.DepthRecorder, "add", slow_add)
    dev = FakeDepthDevice(motion=True)
    code, out = _depth_cli(model, tmp_path, monkeypatch, dev, extra=("--imu",))
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    ok = [r for r in rows if r["t"] == "imu" and r["verdict"] == "ok"]
    assert len(ok) > 100 and rows[-1]["imu"]["counts"]["overflow"] == 0, (len(ok), rows[-1]["imu"]["counts"])
    assert [r for r in rows if r["t"] == "depth"]


def test_the_depth_budget_is_undecided_without_two_bounded_states_and_fails_on_a_trailing_wait():
    """Codex 7e-1 rounds 2-4 P2: one bounded STATE gives no interval (undecided); bounded STATEs that stopped 0.9 s
    before the sensors did have already waited past the limit (a fail, not a pass)."""
    from types import SimpleNamespace

    from forklift_core.sensors.depth_cfg import load_depth_config

    cfg = load_depth_config()
    base = dict(depth_max_gap_ns=70_000_000, _depth_last_rx=10_000_000_000, depth_end_ns=10_050_000_000,
                max_state_delay_s=0.004, max_state_gap_s=0.0, _last_state_rx=10_040_000_000, _depth_off=[])
    one = ro.Observer.depth_budget(SimpleNamespace(**base, state_bounded=1), cfg)
    assert one["ok"] is None
    two = ro.Observer.depth_budget(SimpleNamespace(**{**base, "max_state_gap_s": 0.02}, state_bounded=2), cfg)
    assert two["ok"] is True
    late = ro.Observer.depth_budget(SimpleNamespace(**{**base, "_last_state_rx": 9_150_000_000}, state_bounded=5), cfg)
    assert late["ok"] is False and late["max_state_gap_s"] == pytest.approx(0.9)


# --- 5b-2a: the IMU through the D435i owner (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.3) ---------------
class FakeOwnerHold:
    """``d435i_owner.hold_d435i``'s shape: ``start``/``close`` by the holder, the owner's IMU face attaches a consumer
    that a thread feeds -- gyro and accel, 200 Hz -- while the owner runs."""

    def __init__(self, *, fail_close=False, approvable=False):
        import threading

        self.fail_close, self.started, self.closed = fail_close, False, False
        self.consumer = None
        self._halt = threading.Event()
        self._thread = None
        hold = self

        class Face:
            def start(self, on_sample, on_lost=None):
                hold.consumer = (on_sample, on_lost)

            def stop(self):
                hold.consumer = None

            def profile_info(self):
                return {"actual": {"gyro_hz": 200, "accel_hz": 200}, "rate_fallback": None,
                        "owner": {"serial": "SN1", "profile_sha256": "ab" * 32, "approvable": approvable}}

        class Owner:
            serial, profile_sha256, mount_record, ring = "SN1", "ab" * 32, "0123456789ab", None
            facts = {"device": {"serial": "SN1", "usb": "3.2"}, "image": "sha256:img"}

            def __init__(self):
                self.approvable = approvable

            def imu_face(self):
                return Face()

            def stream_counts(self):
                return {"depth": {"frames": 30, "last_t1_ns": 1}, "color": {"frames": 0, "last_t1_ns": None}}

        self.owner = Owner()

    def start(self):
        import threading

        self.started = True

        def run():
            while not self._halt.is_set():
                c = self.consumer
                if c is not None:
                    dev = (time.monotonic_ns() // 1000) % (1 << 32)
                    c[0]("g", dev, 0.0, "hardware_clock", (0.0, 0.0, 0.0))
                    c[0]("a", dev, 0.0, "hardware_clock", (0.0, -9.81, 0.0))
                time.sleep(0.005)

        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()

    def close(self):
        self._halt.set()
        if self._thread is not None:
            self._thread.join()
        if self.fail_close and self.started:
            raise RuntimeError("stop timed out")
        self.closed = True


def _owner_cli(model, tmp_path, monkeypatch, hold, *, extra=(), seen=None):
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    monkeypatch.setattr(ro, "open_raw", lambda p, baud=None, **kw: os.dup(model))
    out = tmp_path / "obs.jsonl"

    def factory(imu_cfg, depth_cfg, cam, gap):
        if seen is not None:
            seen.update(imu_cfg=imu_cfg, depth_cfg=depth_cfg, cam=cam, gap=gap)
        if isinstance(hold, Exception):
            raise hold
        return hold

    code = ro.main(["--device", "/dev/model", "--out", str(out), "--seconds", "1.0", "--imu", "--owner", "d435i",
                    *extra], owner_factory=factory)
    return code, out


def test_the_owner_needs_the_imu_and_refuses_the_depth_flag(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(ro, "writer_marker", lambda device, bench: None)
    out = tmp_path / "obs.jsonl"
    assert ro.main(["--device", "/dev/null", "--out", str(out), "--seconds", "1", "--owner", "d435i"]) == 2
    assert "--owner needs --imu" in json.loads(capsys.readouterr().out)["why"]
    assert ro.main(["--device", "/dev/null", "--out", str(out), "--seconds", "1", "--imu", "--depth",
                    "--owner", "d435i"]) == 2
    assert "--depth" in json.loads(capsys.readouterr().out)["why"]
    assert not out.exists()


def test_the_imu_through_the_owner_is_recorded_with_the_capture_it_was_taken_on(model, tmp_path, monkeypatch,
                                                                                 capsys):
    hold, seen = FakeOwnerHold(), {}
    code, out = _owner_cli(model, tmp_path, monkeypatch, hold, seen=seen)
    res = json.loads(capsys.readouterr().out)
    assert code == 0 and res["result"] == "ok" and res["complete"], res
    assert hold.started and hold.closed and hold.consumer is None
    from forklift_core.sensors.camera_owner_cfg import load_camera_owner
    from forklift_core.sensors.depth_cfg import load_depth_config
    from forklift_core.sensors.imu_source import load_imu_source_config

    assert seen["cam"] == load_camera_owner() and seen["depth_cfg"] == load_depth_config()
    assert seen["imu_cfg"] == load_imu_source_config() and seen["gap"] == 0.1
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    head = rows[0]["imu"]["owner"]
    assert head["device"] == "d435i" and head["colour"] is False
    import hashlib

    assert head["camera_owner_sha256"] == hashlib.sha256((REPO / "config/real/camera_owner.yaml").read_bytes()).hexdigest()
    assert head["depth_config_sha256"] == hashlib.sha256((REPO / "config/real/depth.yaml").read_bytes()).hexdigest()
    prof = [r for r in rows if r["t"] == "owner_profile"]
    assert len(prof) == 1 and prof[0]["profile_sha256"] == "ab" * 32 and prof[0]["facts"]["image"] == "sha256:img"
    assert prof[0]["serial"] == "SN1" and prof[0]["mount_record"] == "0123456789ab" and prof[0]["approvable"] is False
    streams = [r for r in rows if r["t"] == "owner_streams"]
    assert streams and streams[-1]["final"] is True and streams[-1]["streams"]["depth"]["frames"] == 30
    assert len(streams[-1]["load"]["loadavg"]) == 3
    assert len([r for r in rows if r["t"] == "imu" and r["verdict"] == "ok"]) > 50
    _replay_reads(rows)
    from forklift_core.live.replay_record import _ImuVerifier
    from forklift_core.sensors.imu_source import ImuSourceConfig

    ver = _ImuVerifier(ImuSourceConfig(**rows[0]["imu"]["config"]))
    for r in rows:
        if r["t"] in ("imu", "imu_gen"):
            ver.row(r)
    ver.finish(rows[-1]["imu"]["last_generation_ns"])
    assert ver.mismatches == 0, ver.first_mismatch


def test_the_owner_face_carries_the_loss_to_the_recorded_source(model, tmp_path, monkeypatch, capsys):
    hold = FakeOwnerHold()
    real_start = hold.start

    def start_then_lose():
        import threading

        real_start()

        def lose():  # after the face attached: the owner's loss notice through it
            time.sleep(0.3)
            hold.consumer[1]("device_removed")

        threading.Thread(target=lose, daemon=True).start()

    hold.start = start_then_lose
    code, out = _owner_cli(model, tmp_path, monkeypatch, hold)
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert any(r["t"] == "imu_gen" and str(r["why"]).startswith("lost:device_removed") for r in rows)


def test_a_busy_camera_is_refused_before_the_board_link_opens(model, tmp_path, monkeypatch, capsys):
    from forklift_core.sensors.device_lock import CameraBusy

    opened = []
    real_open_first = ReconnectingLink.open_first
    monkeypatch.setattr(ReconnectingLink, "open_first", lambda self, *a: opened.append(1) or real_open_first(self, *a))
    code, out = _owner_cli(model, tmp_path, monkeypatch, CameraBusy("SN1", 4242))
    res = json.loads(capsys.readouterr().out)
    assert code == 2 and res["result"] == "refused" and "camera_busy" in res["why"] and opened == []
    end = [json.loads(x) for x in out.read_text().splitlines()][-1]
    assert end["t"] == "end" and end["result"] == "refused" and end["complete"] is False


def test_a_failure_after_the_camera_lock_lets_it_go(model, tmp_path, monkeypatch, capsys):
    """Codex 5b-2a review round 1 P2: nothing between the lock and the run's own cleanup keeps the camera held."""
    hold = FakeOwnerHold()

    def boom(*a, **kw):
        raise RuntimeError("observer could not be built")

    monkeypatch.setattr(ro, "Observer", boom)
    with pytest.raises(RuntimeError, match="observer"):
        _owner_cli(model, tmp_path, monkeypatch, hold)
    assert hold.closed and not hold.started


def test_a_held_board_lets_the_camera_go_even_if_the_slam_socket_close_fails(model, tmp_path, monkeypatch, capsys):
    """Codex 5b-2a review round 2 P2: the board held at the first opening -- the camera is let go and the refusal
    written whatever the SLAM bridge's close raises."""
    from forklift_core.live.executor_lock import DeviceBusy

    class Sock:
        def close(self):
            raise OSError("socket close failed")

    class FakeSlam:
        src = type("src", (), {"link": type("link", (), {"sock": Sock()})()})()

        def flush(self):
            pass

        def summary(self):
            return {"fake": True}

    monkeypatch.setattr(ro, "_slam_parts", lambda args, lidar: {})
    monkeypatch.setattr(ro, "_slam_start", lambda args, parts, rec, lidar: FakeSlam())

    def held(self, *a):
        raise DeviceBusy("/dev/model", {"pid": 4242, "tool": "teleop_bridge"})

    monkeypatch.setattr(ReconnectingLink, "open_first", held)
    hold = FakeOwnerHold()
    code, out = _owner_cli(model, tmp_path, monkeypatch, hold, extra=("--slam", str(tmp_path / "slam.sock")))
    assert code == 2 and hold.closed and not hold.started
    end = [json.loads(x) for x in out.read_text().splitlines()][-1]
    assert end["t"] == "end" and end["result"] == "refused" and end["complete"] is False
    assert end["slam_close_error"] == "OSError: socket close failed"


def test_the_imu_config_hash_is_of_the_bytes_parsed(model, tmp_path, monkeypatch, capsys):
    """Codex 5b-2a review round 1 P2: parsed and hashed from one read, whatever happens to the file afterwards."""
    import hashlib
    import shutil

    cfg = tmp_path / "imu.yaml"
    shutil.copy(REPO / "config/real/imu.yaml", cfg)
    first = cfg.read_bytes()
    real_from = ro.imu_source_config_from

    def parse_then_swap(raw):
        out = real_from(raw)
        cfg.write_text(first.decode() + "\n# changed after the parse\n")
        return out

    monkeypatch.setattr(ro, "imu_source_config_from", parse_then_swap)
    code, out = _owner_cli(model, tmp_path, monkeypatch, FakeOwnerHold(), extra=("--imu-config", str(cfg)))
    head = [json.loads(x) for x in out.read_text().splitlines()][0]["imu"]
    assert head["config_sha256"] == hashlib.sha256(first).hexdigest()


def test_without_camera_owner_yaml_the_owner_runs_diagnostic(model, tmp_path, monkeypatch, capsys):
    hold, seen = FakeOwnerHold(), {}
    code, out = _owner_cli(model, tmp_path, monkeypatch, hold, seen=seen,
                           extra=("--camera-owner-config", str(tmp_path / "none.yaml")))
    assert code == 0 and seen["cam"] is None
    head = [json.loads(x) for x in out.read_text().splitlines()][0]["imu"]["owner"]
    assert head["camera_owner_sha256"] is None and head["colour"] is False


def test_a_failed_owner_close_leaves_the_record_incomplete(model, tmp_path, monkeypatch, capsys):
    code, out = _owner_cli(model, tmp_path, monkeypatch, FakeOwnerHold(fail_close=True))
    res = json.loads(capsys.readouterr().out)
    assert code == 1 and res["result"] == "imu_stop_failed" and not res["complete"]
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert any(r["t"] == "imu_error" and r["stage"] == "stop" for r in rows)


def test_an_out_of_range_clock_rate_is_recorded_and_warned_and_observation_goes_on(capsys):
    """plan 2026-12-10-rate-guard-autonomy-observe D5: observe drives nothing -- a rate found out of range is a row
    and one warning, never a refusal; the 4b approval reads the row (D5b)."""
    from types import SimpleNamespace

    from forklift_core.mcu_link.messages import FaultFlag, McuState, RejectReason, StateFlag

    class _Link:
        link = None
        ever_connected = True

    obs = ro.Observer(_Link(), ro.Record(io.StringIO()), lidar=lidar_cfg.load_lidar_config())
    edges = iter([False, True, False])
    verdicts = iter(["unverified", "out_of_range", "out_of_range"])
    fake = SimpleNamespace(guard=SimpleNamespace(verdict="unverified"), reset=lambda: None)

    def on_sample():
        fake.guard.verdict = next(verdicts)
        return next(edges)

    fake.on_sample = on_sample
    fake.view = lambda: {"verdict": fake.guard.verdict, "range": [1.01, None]}
    obs.rate = fake

    def st(t):
        return McuState(mcu_time_us=t, boot_id=3, arm_gen=0, last_rx_seq=1, mode=Mode.DISARMED,
                        reject_reason=RejectReason.NONE, fault_flags=FaultFlag(0), wheel_count_left=0,
                        wheel_count_right=0, wheel_rate_left_rad_s=0.0, wheel_rate_right_rad_s=0.0, steering_rad=0.0,
                        lift_m=0.0, current_ma=(0, 0, 0, 0), duty_e4=(0, 0, 0, 0), driver_status=(0, 0, 0, 0),
                        rx_errors=0, cycle_overruns=0, flags=StateFlag(0))

    for k in range(3):
        obs._on_state(st(1000 * (k + 1)), 10**9 + k * 10**7)  # noqa: SLF001
    rows = [json.loads(x) for x in obs.rec.f.getvalue().splitlines()]
    rate = [r for r in rows if r["t"] == "rate"]
    assert [r["verdict"] for r in rate] == ["out_of_range"] and rate[0]["boot_id"] == 3
    assert sum(r["t"] == "state" for r in rows) == 3  # every STATE still recorded
    assert capsys.readouterr().err.count("clock rate is out of range") == 1
