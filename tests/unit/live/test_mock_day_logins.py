"""The mock day's model-peer scan leaves out a login's own processes only (tests/integration/mock_day/logins.py)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration" / "mock_day"))
import logins  # noqa: E402

PROCS = {1: (0, "systemd", 0), 10: (0, "sshd", 1), 11: (0, "sshd", 10), 12: (1000, "sshd", 11),
         20: (1000, "bash", 12), 21: (1000, "sshd", 20),  # one of ours named sshd: its parent is ours
         22: (1000, "other", 11),
         30: (1000, "systemd", 1), 31: (1000, "(sd-pam)", 30),  # the login's service manager and its PAM helper
         32: (1000, "(sd-pam)", 20), 33: (1000, "systemd", 20), 34: (1000, "(sd-pam)", 33)}  # named so under ours


class Proc:
    def uid(self, pid):
        return PROCS[pid][0]

    def comm(self, pid):
        if pid not in PROCS:
            raise FileNotFoundError(pid)
        return PROCS[pid][1]


def test_only_the_login_services_own_processes_are_left_out():
    got = [p for p in (*PROCS, 99) if logins.is_login(Proc(), p, parent_of=lambda p: PROCS[p][2])]
    assert got == [11, 12, 31]


def test_a_bridge_without_the_models_port_or_its_record_is_refused():
    """Codex 2026-12-17: a settings file not written left the launch script its default, the real board's port."""
    run = ["tools/teleop_bridge.py", "--device"]
    assert logins.model_port_refusal([*run, "/dev/pts/3", "--bench", "b.json"]) is None
    assert logins.model_port_refusal([*run, "/dev/pts/3"]) == "mock_day_no_bench_record"
    assert logins.model_port_refusal([*run, "/dev/forklift-mcu", "--bench", "b"]) == "mock_day_not_a_pty:/dev/forklift-mcu"
    assert logins.model_port_refusal(["tools/teleop_bridge.py", "--bench", "b"]) == "mock_day_not_a_pty:none"


def test_the_mock_bridge_reads_the_trucks_board_name(monkeypatch, tmp_path):
    """The model's STATE says estop_unwired as the truck's does: without the waiver in the name no arm goes through
    (ws1 32403, 2026-12-24)."""
    import sys

    from forklift_core.mcu_link.build_policy import estop_waived

    monkeypatch.setenv("MOCK_DAY_BENCH", str(tmp_path / "world" / "bench.json"))
    (tmp_path / "world").mkdir()
    (tmp_path / "world" / "bench.json").write_text("{}")
    monkeypatch.setattr(sys, "path", list(sys.path))
    monkeypatch.syspath_prepend(str(Path(logins.__file__).resolve().parents[3] / "tools"))
    import real_mcu_link as rml

    monkeypatch.setattr(rml.ReconnectingLink, "__init__", rml.ReconnectingLink.__init__)
    logins.name_the_board(["bridge.py"])
    assert estop_waived(rml.ReconnectingLink("/dev/pts/0").product_reader(3))
