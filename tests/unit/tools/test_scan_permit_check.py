"""tools/hwday/scan_permit_check.py and the scan receiver's lifetime lock (④a Task 1): the socket is given back on an
early failure, and the end never removes a newer receiver's name."""

import importlib.util
from pathlib import Path

import pytest

from forklift_core.sensors import scan_feed as sf
from forklift_core.sensors import scan_receiver as sr

REPO = Path(__file__).resolve().parents[3]


def _tool():
    spec = importlib.util.spec_from_file_location("scan_permit_check", REPO / "tools" / "hwday" / "scan_permit_check.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_a_bad_mount_after_the_bind_gives_the_socket_back(tmp_path):
    sock = tmp_path / "scan.sock"
    with pytest.raises(Exception):  # noqa: B017 -- whatever the mount parser raises
        _tool().main(["--socket", str(sock), "--mount", "not,a,mount", "--out", str(tmp_path / "t.jsonl")])
    sf.bind_socket(sock).close()


def test_an_output_that_cannot_be_opened_gives_the_socket_back(tmp_path):
    sock = tmp_path / "scan.sock"
    with pytest.raises(OSError):
        _tool().main(["--socket", str(sock), "--until", "0.01", "--out", str(tmp_path / "no" / "such" / "t.jsonl")])
    sf.bind_socket(sock).close()


def test_the_end_never_removes_a_newer_receivers_name(tmp_path, monkeypatch):
    sock = tmp_path / "scan.sock"
    newer = []
    orig = sr.HeldSocket.close

    def close(self):
        mine = self._receiver is not None and not newer
        orig(self)
        if mine:
            newer.append(sr.claim(sock))  # a newer receiver right after this one's close

    monkeypatch.setattr(sr.HeldSocket, "close", close)
    assert _tool().main(["--socket", str(sock), "--until", "0.05", "--out", str(tmp_path / "t.jsonl")]) == 0
    try:
        assert newer and sock.exists()
    finally:
        for r in newer:
            r.close()
