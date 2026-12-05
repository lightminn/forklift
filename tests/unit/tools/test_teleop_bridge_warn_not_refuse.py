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
    code, rows = _run(tmp_path, "--no-degrade", "--scan-socket", sock)
    assert code == 0
    assert rows[0]["teleop"]["degrade"] is False and rows[0]["teleop"]["lidar"] == "mount_unmeasured"
    assert not Path(sock).exists()  # no socket was made for a lidar the session does not use


def test_a_scan_socket_that_cannot_be_bound_starts_a_non_degrade_session_without_the_lidar(tmp_path, capsys):
    sock = str(tmp_path / "no-such-dir" / "s.sock")
    code, rows = _run(tmp_path, "--no-degrade", "--scan-socket", sock, "--lidar-mount", "0.9,0,1.05,0")
    assert code == 0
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
    made = []
    orig = tb.Bridge.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        made.append(self)

    monkeypatch.setattr(tb.Bridge, "__init__", init)
    code, rows = _run(tmp_path)
    assert code == 0
    assert any("설정 파일이 바뀌었" in n and "vehicle" in n for n in made[0].notes(0))
    row = next(r for r in rows if r.get("t") == "config_changed")
    assert row["what"] == ["vehicle"]
    assert row["now"]["vehicle"] == tb._file_identity(tb.VEHICLE_YAML)["sha256"]  # noqa: SLF001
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
    prof = tb.REPO / "config" / "profiles" / "m1_m3" / "m1_rev_v005.yaml"
    code, rows = _run(tmp_path, "--profile", str(prof))
    assert code == 2 and "start again" in capsys.readouterr().err
    assert any(r.get("t") == "refused" and r.get("why") == "config_changed" for r in rows)
    assert not any(r.get("t") == "config_changed" for r in rows)
