"""docs/plans/2026-12-08-real-slam-launch-hook.md: the operating run starts its own SLAM bridge when --slam-bridge is
omitted or ``launch`` (a given socket is still taken), checks the current site right before the board opens, and
closes the bridge in its cleanup after the sources."""

import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import real_autonomy as tool  # noqa: E402

from forklift_core.live import real_slam_launch as rsl  # noqa: E402
from forklift_core.live import site_pointer as sp  # noqa: E402


class _Rec:
    def __init__(self):
        self.rows = []

    def put(self, row):
        self.rows.append(row)


def _prep(tmp_path):
    paths = SimpleNamespace(s10a=tmp_path / "s10a.yaml", site_record=tmp_path / "site.yaml",
                            registry=tmp_path / "site_registry.yaml", bundle_root=tmp_path)
    return SimpleNamespace(data={}, paths=paths, site=SimpleNamespace(row={"registration_id": "R1", "map_id": "M1"}),
                           hashes={"s10a": "a" * 64, "site_record": "b" * 64})


def _rr(prep):
    return SimpleNamespace(RunPaths=lambda **kw: kw, prepare_run=lambda paths, stop: prep,
                           run_time_setting=lambda data, key, default: default,
                           header_row=lambda prep, synthetic, extra: {"t": "header", **extra},
                           run_warning_lines=lambda prep: [], precondition_warning_lines=lambda prep: [])


def _args(tmp_path, *extra):
    return tool.build_parser().parse_args(["--run", "--client", "real", "--device", str(tmp_path / "tty"),
                                           "--scan-socket", str(tmp_path / "scan.sock"),
                                           "--out-dir", str(tmp_path / "rec"), "--duration-s", "1", *extra])


class _Launch:
    socket = "/run/user/x/forklift/slam_t/slam.sock"
    warnings = []


def _body(tmp_path, monkeypatch, *extra, start=None, stale=(), stop=None):
    """``_real_body`` up to the board opening, which the factory refuses (``device_unopenable``): what happened in
    which order, the code, the end row, held and the record."""
    order, prep, waits = [], _prep(tmp_path), []

    def fake_start(p, **kw):
        order.append(("start", kw))
        if start is not None:
            raise start
        return _Launch()

    def fake_check(paths, *, row, s10a_sha256, site_record_sha256, wait_s, stop):
        order.append(("current_site", row["registration_id"], s10a_sha256, site_record_sha256))
        waits.append((wait_s, stop))
        if stop is not None and "current_site_stale:stopped" in stale:
            stop.set()  # the signal arrives while the registry lock is waited on (Codex impl round 2 P3)
        return list(stale)

    monkeypatch.setattr(tool, "_claim_scan_socket", lambda path, held: order.append(("claim", str(path))))
    monkeypatch.setattr(rsl, "start", fake_start)
    monkeypatch.setattr(sp, "current_site_refusal", fake_check)
    monkeypatch.setattr(sp, "read_pointer", lambda root: {"s10a": "/elsewhere/s10a.yaml", "registration_id": "R0",
                                                          "map_id": "M0", "s10a_sha256": "c" * 64,
                                                          "site_record_sha256": "b" * 64,
                                                          "site_record": str(prep.paths.site_record),
                                                          "registry": str(prep.paths.registry),
                                                          "bundle_root": str(prep.paths.bundle_root)})

    def factory(device):
        order.append(("open", device))
        raise OSError("no board here")

    held = SimpleNamespace(scan_path=None, scan_receiver=None, tr=None)
    end, rec = {"reason": None, "opened": []}, _Rec()
    import real_loop_transport as rlt

    code = tool._real_body(_args(tmp_path, *extra), rlt, _rr(prep), RuntimeError, rec, held, end, stop,  # noqa: SLF001
                           factory, None)
    _body.waits = waits
    return order, code, end, held, rec


@pytest.mark.parametrize("extra", [(), ("--slam-bridge", "launch")])
def test_an_omitted_or_launch_bridge_is_started_after_the_scan_claim_and_before_the_site_check_and_board(
        tmp_path, monkeypatch, extra):
    order, code, end, held, rec = _body(tmp_path, monkeypatch, *extra)
    assert [o[0] for o in order] == ["claim", "start", "current_site", "open"]
    kw = order[1][1]
    assert kw["out_dir"] == Path(tmp_path / "rec") and 0 < kw["timeout_s"] <= 30.0
    assert held.slam_launch is not None and held.slam_socket == _Launch.socket
    assert order[2][1:] == ("R1", "a" * 64, "b" * 64)
    wait_s, _ = _body.waits[0]
    assert 0 < wait_s <= 30.0  # the registry lock is waited on only to the start deadline (Codex impl r1 P2-1)
    assert code == 2 and end["reason"].startswith("device_unopenable")


@pytest.mark.parametrize("extra, cores", [((), None), (("--slam-cores", "any"), None), (("--slam-cores", "3,4"), "3,4")])
def test_the_launched_bridge_gets_the_cores_asked_for(tmp_path, monkeypatch, extra, cores):
    from forklift_core import own_cores

    monkeypatch.setattr(own_cores, "take", lambda: None)  # (this process's own cores stay)
    monkeypatch.setattr(own_cores, "others_text", lambda: None)
    order, _, _, _, rec = _body(tmp_path, monkeypatch, *extra)
    assert order[1][1]["cpuset"] == cores
    (row,) = [r for r in rec.rows if r["t"] == "own_cores"]
    assert row["slam"] == cores


def test_cores_that_are_no_list_are_refused_at_the_command_line(tmp_path, capsys):
    with pytest.raises(SystemExit):
        _args(tmp_path, "--slam-cores", "3-4")
    assert "--slam-cores" in capsys.readouterr().err


def test_a_refused_launch_never_opens_the_board_and_says_why(tmp_path, monkeypatch, capsys):
    order, code, end, held, rec = _body(tmp_path, monkeypatch, start=rsl.LaunchRefused("image_missing", "no tag"))
    assert [o[0] for o in order] == ["claim", "start"]
    assert code == 2 and end["refused"] == ["slam_launch:image_missing"]
    assert end["slam_launch"] == {"reason": "slam_launch:image_missing", "detail": "no tag"}
    assert getattr(held, "slam_launch", None) is None
    assert "slam_launch:image_missing" in capsys.readouterr().err


def test_a_stale_site_never_opens_the_board_and_names_the_values_to_match(tmp_path, monkeypatch, capsys):
    stale = ["current_site_stale:s10a_sha256", "current_site_stale:paths:s10a"]
    order, code, end, held, rec = _body(tmp_path, monkeypatch, stale=stale)
    assert [o[0] for o in order] == ["claim", "start", "current_site"]
    assert code == 2 and end["refused"] == stale
    run, ptr = end["current_site"]["run"], end["current_site"]["pointer"]
    assert run["s10a"] == os.path.realpath(tmp_path / "s10a.yaml") and run["registration_id"] == "R1"
    assert run["s10a_sha256"] == "a" * 64 and run["map_id"] == "M1"
    assert ptr["s10a"] == "/elsewhere/s10a.yaml" and ptr["registration_id"] == "R0"
    assert held.slam_launch is not None  # the launch is the cleanup's to close
    err = capsys.readouterr().err
    assert "current_site_stale:paths:s10a" in err and "/elsewhere/s10a.yaml" in err


def test_a_signal_while_the_registry_lock_is_waited_on_ends_as_a_signal_with_the_board_closed(tmp_path, monkeypatch):
    import threading

    stop = threading.Event()
    order, code, end, held, rec = _body(tmp_path, monkeypatch, "--slam-bridge", str(tmp_path / "b.sock"),
                                        stale=["current_site_stale:stopped"], stop=stop)
    assert [o[0] for o in order] == ["claim", "current_site"]
    assert end["reason"] == "signal" and "current_site" not in end


def test_a_given_socket_is_taken_with_a_warning_and_the_site_is_still_checked(tmp_path, monkeypatch):
    sock = str(tmp_path / "bridge.sock")
    order, code, end, held, rec = _body(tmp_path, monkeypatch, "--slam-bridge", sock)
    assert [o[0] for o in order] == ["claim", "current_site", "open"]
    assert getattr(held, "slam_launch", None) is None and held.slam_socket == sock
    assert {"t": "warning", "kind": "slam_bridge_given", "socket": sock} in rec.rows


def test_the_cleanup_closes_the_bridge_after_the_sources_and_before_the_camera_and_record(monkeypatch):
    order = []
    monkeypatch.setattr(tool, "_release_device", lambda held, why: order.append("release"))
    monkeypatch.setattr(tool, "_remove_scan_path", lambda held: None)
    monkeypatch.setattr(tool, "_close_camera", lambda held, end: order.append("camera"))
    monkeypatch.setattr(tool, "_publish_final", lambda held: None)
    monkeypatch.setattr(tool, "_write", lambda *a, **k: None)
    monkeypatch.setattr(rsl, "close", lambda launch, **kw: order.append("slam_close") or {"ok": True, "how": "exited"})
    sources = SimpleNamespace(closers=[lambda: order.append("sources")])
    held = SimpleNamespace(tr=None, run=None, sources=sources, prep=None, server=None, slam_launch=_Launch(),
                           body_code=2)

    class Rec:
        def close(self, end):
            order.append("record")
            return True

    end = {}
    tool._real_cleanup(held, Rec(), end)  # noqa: SLF001
    assert order == ["release", "sources", "slam_close", "camera", "record"]
    assert end["slam_launch_close"] == {"ok": True, "how": "exited"}


def test_a_failed_scan_cleanup_still_closes_the_bridge(monkeypatch):
    """Codex impl round 1 P2-2: a receiver close that raises is recorded and the sources and the bridge still close."""
    order = []
    monkeypatch.setattr(tool, "_release_device", lambda held, why: order.append("release"))

    def boom(held):
        raise OSError("lock fd")

    monkeypatch.setattr(tool, "_remove_scan_path", boom)
    monkeypatch.setattr(tool, "_close_camera", lambda held, end: order.append("camera"))
    monkeypatch.setattr(tool, "_publish_final", lambda held: None)
    monkeypatch.setattr(tool, "_write", lambda *a, **k: None)
    monkeypatch.setattr(rsl, "close", lambda launch, **kw: order.append("slam_close") or {"ok": True})
    held = SimpleNamespace(tr=None, run=None, sources=SimpleNamespace(closers=[lambda: order.append("sources")]),
                           prep=None, server=None, slam_launch=_Launch(), body_code=2, scan_path="/x/scan.sock")

    class Rec:
        def close(self, end):
            order.append("record")
            return True

    end = {}
    tool._real_cleanup(held, Rec(), end)  # noqa: SLF001
    assert order == ["release", "sources", "slam_close", "camera", "record"]
    assert end["scan_socket_left"]["why"].startswith("OSError")


def test_the_operating_run_no_longer_needs_a_bridge_socket(tmp_path, capsys):
    assert tool.main(["--run", "--client", "real"]) == 2
    assert "real_needs_slam_bridge" not in json.loads(capsys.readouterr().out)["refused"]
