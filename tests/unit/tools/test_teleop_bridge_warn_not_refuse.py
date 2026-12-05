"""The teleop bridge warns, records and goes on where it used to refuse on a missing or changed part (user decision
2026-12-05, lead items 1, 2, 5, 6): an unmeasured lidar mount and a scan socket that cannot be bound start a
non-DEGRADE session without the lidar, with the console naming what to do next; the wheel watch's warnings reach the
console; a configuration changed while starting is recorded with its new hashes and the session goes on."""
import json
from pathlib import Path

import teleop_bridge as tb
from forklift_core.sensors import lidar_cfg

FLAGS = ["--empty-forks", "--forks-clear", "--lift-low", "--no-open-recovery"]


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


def _run(tmp_path, *extra):
    rec = tmp_path / "run.jsonl"
    code = tb.main(["--device", "/dev/null", "--port", "0", "--record", str(rec), "--duration-s", "0.2", *FLAGS,
                    *extra])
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
    b = tb.Bridge(NoDevice(), confirmed=set(), safety_watch=False, degrade=False, lidar_note="mount_unmeasured")
    notes = b.notes(0)
    hint = [n for n in notes if n.startswith("라이다 없음")]
    assert hint and "장착 미측정" in hint[0] and "주행 불가" in hint[0] and "DEGRADE" in hint[0]
    assert b.lidar_view() == {"state": "unconfigured", "reason": "mount_unmeasured"}


def test_a_survey_or_profile_session_without_the_lidar_is_not_told_to_switch_to_degrade():
    b = tb.Bridge(NoDevice(), confirmed=set(), safety_watch=False, degrade=False, lidar_note="socket_bind_failed")
    b.survey = object()  # a survey session: always non-DEGRADE (plan 2.8)
    hint = [n for n in b.notes(0) if n.startswith("라이다 없음")]
    assert hint and "소켓 바인딩 실패" in hint[0] and "DEGRADE" not in hint[0]


def test_a_non_degrade_session_with_its_lidar_gets_no_lidar_hint():
    b = tb.Bridge(NoDevice(), confirmed=set(), safety_watch=False, degrade=False)
    assert not [n for n in b.notes(0) if n.startswith("라이다 없음")]


def test_the_wheel_watch_warnings_reach_the_console():
    b = tb.Bridge(NoDevice(), confirmed=set(), degrade=False)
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
    # the hashes the files had while the scan permit and the bridge loaded them (equal before and after): the
    # record's "now" is those, not a read after the check (Codex r1 P1-2)
    loaded = {**tb.loaded_files(), "bridge_params": "b" * 64}
    monkeypatch.setattr(tb, "loaded_files", lambda: dict(loaded))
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


def test_files_that_change_while_the_bridge_loads_them_stop_the_start(tmp_path, monkeypatch, capsys):
    """Codex r1 P1-1: the scan permit and the bridge read the vehicle file at two moments -- a file that changed
    between them (or cannot be read) leaves which bytes each took unknown, so the start stops whatever the session."""
    seq = iter([{"vehicle": "a" * 64, "chassis_model": "c" * 64, "bridge_params": "p" * 64},
                {"vehicle": "b" * 64, "chassis_model": "c" * 64, "bridge_params": "p" * 64}])
    monkeypatch.setattr(tb, "loaded_files", lambda: next(seq))
    code, rows = _run(tmp_path)
    assert code == 2 and "while the bridge was loading" in capsys.readouterr().err
    row = next(r for r in rows if r.get("t") == "refused")
    assert row["why"] == "config_changing" and row["before"]["vehicle"] != row["after"]["vehicle"]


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
    code = tb.main(["--device", "/dev/null", "--port", "0", "--duration-s", "0.2", *FLAGS, "--bundle-root", str(root),
                    "--survey", "hall-a", "--site-record", str(site), "--survey-socket", str(tmp_path / "s.sock")])
    err = capsys.readouterr().err
    assert code == 2 and "configuration changed" in err and "start again" in err, err
