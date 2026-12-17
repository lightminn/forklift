"""The mock day's model-peer scan leaves out ssh logins only (tests/integration/mock_day/logins.py)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration" / "mock_day"))
import logins  # noqa: E402

PROCS = {1: (0, "systemd", 0), 10: (0, "sshd", 1), 11: (0, "sshd", 10), 12: (1000, "sshd", 11),
         20: (1000, "bash", 12), 21: (1000, "sshd", 20),  # one of ours named sshd: its parent is ours
         22: (1000, "other", 11)}


class Proc:
    def uid(self, pid):
        return PROCS[pid][0]

    def comm(self, pid):
        if pid not in PROCS:
            raise FileNotFoundError(pid)
        return PROCS[pid][1]


def test_only_an_sshd_forked_by_the_login_service_is_left_out():
    got = [p for p in (*PROCS, 99) if logins.is_login(Proc(), p, parent_of=lambda p: PROCS[p][2])]
    assert got == [11, 12]
