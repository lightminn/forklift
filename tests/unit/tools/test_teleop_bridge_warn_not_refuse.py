"""The teleop bridge warns, records and goes on where it used to refuse on a missing or changed part (user decision
2026-12-05, lead items 1, 2, 5, 6): an unmeasured lidar mount and a scan socket that cannot be bound start a
non-DEGRADE session without the lidar, with the console naming what to do next; the wheel watch's warnings reach the
console; a configuration changed while starting is recorded with its new hashes and the session goes on."""
import dataclasses
import json
import math
import tempfile
from pathlib import Path

import pytest
import teleop_bridge as tb
from forklift_core.sensors import lidar_cfg



class NoDevice:
    def receive(self, host, now_ns):
        return []

    def transmit(self, host, now_ns):
        pass


def _unmeasured(monkeypatch):
    real = lidar_cfg.load_lidar_config

    def load(*a, **k):
        from dataclasses import replace

        return replace(real(*a, **k), mount_measured=False)

    monkeypatch.setattr(lidar_cfg, "load_lidar_config", load)


def _capture(monkeypatch):
    made = []
    orig = tb.Bridge.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        made.append(self)

    monkeypatch.setattr(tb.Bridge, "__init__", init)
    return made


def _device(tmp_path):
    """A device of this test's own: the bridge takes the executor lock (flock) on the file it opens, and /dev/null is
    one inode for every xdist worker -- two sessions at once in two workers met each other's lock (ws1 2026-12-06,
    device_busy, exit 2). An empty regular file reads like /dev/null (EOF, not a tty: left unconfigured)."""
    dev = tmp_path / "dev"
    dev.touch()
    return str(dev)


def _run(tmp_path, *extra):
    rec = tmp_path / "run.jsonl"
    code = tb.main(["--device", _device(tmp_path), "--port", "0", "--record", str(rec), "--duration-s", "0.2", *extra])
    return code, [json.loads(x) for x in rec.read_text().splitlines()]


def test_an_unmeasured_lidar_mount_starts_a_non_degrade_session_without_the_lidar(tmp_path, monkeypatch, capsys):
    _unmeasured(monkeypatch)
    sock = str(tmp_path / "s.sock")
    assert tb.lidar_setup(sock, None, None, degrade=False) == (None, "mount_unmeasured")
    assert "lidar.yaml" in capsys.readouterr().err
    assert tb.lidar_setup(sock, None, "bad", degrade=False) == 2  # a mask given is still checked (Codex r1 P3)
    made = _capture(monkeypatch)
    code, rows = _run(tmp_path, "--no-degrade", "--scan-socket", sock)
    assert code == 0
    # no scan: the floor permit is the zero one, so nothing moves (test_teleop_bridge_cycle's
    # test_without_a_scan_the_floor_permit_is_zero_and_nothing_moves drives that permit)
    assert made[0].scan_permit is None and made[0].core.floor_permit is tb.no_scan and not made[0].degrade
    assert rows[0]["teleop"]["degrade"] is False and rows[0]["teleop"]["lidar"] == "mount_unmeasured"
    assert not Path(sock).exists()  # no socket was made for a lidar the session does not use


def test_a_scan_socket_that_cannot_be_bound_starts_a_non_degrade_session_without_the_lidar(tmp_path, monkeypatch,
                                                                                            capsys):
    sock = str(tmp_path / "no-such-dir" / "s.sock")
    made = _capture(monkeypatch)
    code, rows = _run(tmp_path, "--no-degrade", "--scan-socket", sock, "--lidar-mount", "0.9,0,1.05,0")
    assert code == 0
    assert made[0].scan_permit is None and made[0].core.floor_permit is tb.no_scan and not made[0].degrade
    row = next(r for r in rows if r.get("t") == "lidar_unconfigured")
    assert row["why"] == "socket_bind_failed" and row["detail"]
    assert "no lidar" in capsys.readouterr().err


def test_a_non_degrade_session_without_the_lidar_tells_the_operator_what_to_do_next():
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=False, lidar_note="mount_unmeasured")
    notes = b.notes(0)
    hint = [n for n in notes if n.startswith("라이다 없음")]
    assert hint and "장착 미측정" in hint[0] and "주행 불가" in hint[0] and "DEGRADE" in hint[0]
    assert b.lidar_view() == {"state": "unconfigured", "reason": "mount_unmeasured"}


def test_a_survey_or_profile_session_without_the_lidar_is_not_told_to_switch_to_degrade():
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=False, lidar_note="socket_bind_failed")
    b.survey = object()  # a survey session: always non-DEGRADE (plan 2.8)
    hint = [n for n in b.notes(0) if n.startswith("라이다 없음")]
    assert hint and "소켓 바인딩 실패" in hint[0] and "DEGRADE" not in hint[0]


def test_a_non_degrade_session_with_its_lidar_gets_no_lidar_hint():
    b = tb.Bridge(NoDevice(), safety_watch=False, degrade=False)
    assert not [n for n in b.notes(0) if n.startswith("라이다 없음")]


def test_the_wheel_watch_warnings_reach_the_console():
    b = tb.Bridge(NoDevice(), degrade=False)
    assert b.core.watch is not None
    assert not [n for n in b.notes(0) if "바퀴 감시" in n]
    b.core.watch.counts["watch_wheel"] = 3
    line = [n for n in b.notes(0) if "바퀴 감시" in n]
    assert line and "3" in line[0] and "멈추지 않" in line[0]


def test_a_configuration_changed_while_starting_is_recorded_and_the_session_goes_on(tmp_path, monkeypatch, capsys):
    real = tb.config_identity

    def stale(*a, **k):
        out = real(*a, **k)
        out["vehicle"] = {**out["vehicle"], "sha256": "0" * 64}
        return out

    monkeypatch.setattr(tb, "config_identity", stale)
    # the hashes of the bytes the bridge parsed (one read, LoadedConfig): the record's "now" is those, not a read
    # after the check (Codex r1 P1-2, r2 P1)
    one = tb.load_config_once()
    loaded = {**one.hashes, "bridge_params": "b" * 64}
    monkeypatch.setattr(tb, "load_config_once", lambda: dataclasses.replace(one, hashes=dict(loaded)))
    made = _capture(monkeypatch)
    code, rows = _run(tmp_path)
    assert code == 0
    assert any("설정 파일이 바뀌었" in n and "vehicle" in n for n in made[0].notes(0))
    row = next(r for r in rows if r.get("t") == "config_changed")
    assert row["what"] == ["vehicle", "bridge_params"]
    assert row["now"] == {"vehicle": loaded["vehicle"], "bridge_params": "b" * 64}
    assert not any(r.get("t") == "refused" for r in rows)
    assert "configuration changed" in capsys.readouterr().err


def test_a_profile_session_still_refuses_a_configuration_changed_while_starting(tmp_path, monkeypatch, capsys):
    """A profile's (and a survey's) header is what its analysis or build reads the settings from: it stays refused
    there, and only a plain driving session goes on."""
    real = tb.config_identity

    def stale(*a, **k):
        out = real(*a, **k)
        out["bridge_params"] = {**out["bridge_params"], "sha256": "0" * 64}
        return out

    monkeypatch.setattr(tb, "config_identity", stale)
    empty = tmp_path / "empty.yaml"
    empty.write_text("")  # parses to no profile: still a profile session by its argument (Codex r1 P2-1)
    for n, prof in enumerate((tb.REPO / "config" / "profiles" / "m1_m3" / "m1_rev_v005.yaml", empty)):
        here = tmp_path / str(n)
        here.mkdir()
        code, rows = _run(here, "--profile", str(prof))
        assert code == 2 and "start again" in capsys.readouterr().err
        assert any(r.get("t") == "refused" and r.get("why") == "config_changed" for r in rows)
        assert not any(r.get("t") == "config_changed" for r in rows)


def test_the_scan_permit_and_the_bridge_take_the_one_parse_of_the_files(tmp_path, monkeypatch):
    """Codex r1/r2 P1: the vehicle, chassis and bridge parameter files are read once; the scan permit and the bridge
    get that same vehicle (one speed limit), and the bridge those parameters."""
    import bridge_scan
    from forklift_core.live import real_teleop as rt

    got = []
    real = tb.load_config_once
    monkeypatch.setattr(tb, "load_config_once", lambda: got.append(real()) or got[-1])
    seen = {}
    orig = bridge_scan.ScanPermit.__init__

    def init(self, *a, **k):
        seen.update(k)
        orig(self, *a, **k)

    monkeypatch.setattr(bridge_scan.ScanPermit, "__init__", init)
    made = _capture(monkeypatch)
    code, _rows = _run(tmp_path, "--scan-socket", str(tmp_path / "s.sock"), "--lidar-mount", "0.9,0,1.05,0")
    assert code == 0 and len(got) == 1
    # DEGRADE by default: the permit's v_max is the vehicle's own maximum (no teleop speed cap, user 2026-12-09)
    assert seen["vehicle"] is got[0].vehicle and seen["v_max_mps"] == rt.vehicle_max_axle_mps(got[0].vehicle)
    assert made[0].vehicle is got[0].vehicle and made[0].params is got[0].params


def test_files_that_cannot_be_loaded_stop_the_start_with_a_record(tmp_path, monkeypatch, capsys):
    """Codex r2 P2: a file gone or malformed at the bridge's one read stops the start with 2 and a refused row."""
    def gone():
        raise FileNotFoundError("config/real/teleop_bridge.yaml")

    monkeypatch.setattr(tb, "load_config_once", gone)
    code, rows = _run(tmp_path)
    assert code == 2 and "cannot be loaded" in capsys.readouterr().err
    row = next(r for r in rows if r.get("t") == "refused")
    assert row["why"] == "config_unreadable" and "teleop_bridge.yaml" in row["detail"]


def test_a_survey_without_its_own_teleop_record_refuses_a_changed_configuration_without_failing(tmp_path, monkeypatch,
                                                                                               capsys):
    """Codex r1 P1-3: a survey runs on its own record (no --record): the refusal writes no teleop row and still
    returns 2 instead of failing on the missing record."""
    real = tb.config_identity

    def stale(*a, **k):
        out = real(*a, **k)
        out["vehicle"] = {**out["vehicle"], "sha256": "0" * 64}
        return out

    monkeypatch.setattr(tb, "config_identity", stale)
    site = tmp_path / "site_record.yaml"
    site.write_bytes((tb.REPO / "config" / "real" / "site" / "example_site_record.yaml").read_bytes())
    root = tmp_path / "root"
    root.mkdir()
    code = tb.main(["--device", _device(tmp_path), "--port", "0", "--duration-s", "0.2",
                    "--bundle-root", str(root),
                    "--survey", "hall-a", "--site-record", str(site), "--survey-socket", str(tmp_path / "s.sock")])
    err = capsys.readouterr().err
    assert code == 2 and "configuration changed" in err and "start again" in err, err


def test_the_one_read_parses_and_hashes_the_same_bytes(monkeypatch):
    """Codex r3 P3: each file is read once, as bytes, and those bytes are both parsed and hashed -- no second read
    (read_text or another read_bytes) that could see a file changed in between."""
    import hashlib

    reads = []
    real_bytes, real_text = Path.read_bytes, Path.read_text

    def read_bytes(self):
        data = real_bytes(self)
        reads.append((self.name, hashlib.sha256(data).hexdigest()))
        return data

    def read_text(self, *a, **k):
        raise AssertionError(f"second read of {self}")

    monkeypatch.setattr(Path, "read_bytes", read_bytes)
    monkeypatch.setattr(Path, "read_text", read_text)
    got = tb.load_config_once()
    names = [n for n, _h in reads]
    assert len(names) == 3 and len(set(names)) == 3
    assert [h for _n, h in reads] == [got.hashes["vehicle"], got.hashes["chassis_model"], got.hashes["bridge_params"]]


def _mount_given(turned_deg):
    x, y, z, yaw = lidar_cfg.load_lidar_config().mount
    return f"{x},{y},{z},{math.degrees(yaw) + turned_deg}"


@pytest.mark.parametrize("turned_deg", [None, 0.0, 1.2])
def test_the_record_names_the_lidars_mount_and_another_than_the_files_is_told(tmp_path, monkeypatch, capsys, turned_deg):
    """Truck 2026-12-30: the scans were placed 1.2 deg off the angle the map was built with, and no file said which was used."""
    made = _capture(monkeypatch)
    extra = () if turned_deg is None else (f"--lidar-mount={_mount_given(turned_deg)}",)
    with tempfile.TemporaryDirectory() as short:  # a socket's path has 107 bytes at most
        code, rows = _run(tmp_path, "--scan-socket", f"{short}/s", *extra)
    own = math.degrees(lidar_cfg.load_lidar_config().mount[3])
    head = rows[0]["lidar_mount"]
    assert code == 0 and head["from"] == ("lidar.yaml" if turned_deg is None else "--lidar-mount")
    assert math.remainder(head["yaw_deg"] - own - (turned_deg or 0.0), 360) == pytest.approx(0.0, abs=1e-2)
    told = [n for n in made[0].start_notes if "라이다 장착값" in n]
    assert len(told) == (1 if turned_deg else 0) and ("--lidar-mount" in capsys.readouterr().err) == bool(turned_deg)
    if turned_deg:
        assert head["file"]["yaw_deg"] == pytest.approx(own, abs=1e-2) and f"{own:.1f}°" in told[0]
