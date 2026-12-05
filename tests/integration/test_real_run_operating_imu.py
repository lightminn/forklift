"""The operating REAL run with the D435i owner's IMU (5b-2b; design 2026-12-03-p3-calibrate-d435i-owner.md 3, the
5b-2 plan step 7), end to end on the MCU model as tests/integration/test_real_run_operating.py runs it, with the
owner faked in the child (tests/integration/fake_d435i_owner.py): its camera lock, start, close and release logged,
its face streaming level 200 Hz samples.

- an engineering approval for the opened capture, the level reference for this device and mount -> C7 qualifies the
  IMU: ARM and moving DRIVEs **without the imu bypass**, the delay diagnostics recorded and checked;
- no approval -> C7 closed (``imu_delay_bound_unapproved``): ARM and DRIVE 0 bytes;
- a file the owner reads changed while the run holds the camera -> ``config_changed_since_prep``, 0 bytes;
- the camera held elsewhere -> ``camera_busy``, 0 bytes;
- the owner lost while driving -> no further moving DRIVE, DISARM;
- the sources refused after the owner started -> the owner closed, then its lock released.

CPU: as the other operating runs, 4 CPUs or more."""

from __future__ import annotations

import contextlib
import json
import shutil
import signal
import sys
import time
from pathlib import Path

import pytest
import yaml

pytest.importorskip("websockets")

from test_real_run_operating import (BOUND, REAL, REPO, OperatingConsole, Site, _bypass, _confirm_pallet,  # noqa: E402
                                     _confirm_start, _events, _explain, _lease, _motion_bytes, _register,
                                     _written_moving, operating)
from test_real_run_hil import mcu_model  # noqa: E402,F401

sys.path.insert(0, str(REPO / "tools"))
import imu_delay_check  # noqa: E402

PROFILE = "ab" * 32
MOUNT = ("SN-D435I-E2E", "0123456789ab")


def owner_site(root, *, approval=True):
    def over(cfg):
        imu = yaml.safe_load((cfg / "imu.yaml").read_text())
        imu["timing"].update(delay_bound_s=0.03, measured=False)
        if approval:
            imu["timing"].update(basis="engineering", decision_id="D-IMU-E2E", basis_doc=BOUND,
                                 applies_to={"profile_sha256": PROFILE})
        (cfg / "imu.yaml").write_text(yaml.safe_dump(imu, sort_keys=False))
        watch = yaml.safe_load((cfg / "safety_watch.yaml").read_text())
        watch["imu"]["level_ref_for"] = {"serial": MOUNT[0], "mount_record": MOUNT[1]}
        (cfg / "safety_watch.yaml").write_text(yaml.safe_dump(watch, sort_keys=False))
        depth = yaml.safe_load((REAL / "depth.yaml").read_text())
        depth["mount"]["record"] = {"serial": MOUNT[0], "sha12": MOUNT[1]}
        (cfg / "depth.yaml").write_text(yaml.safe_dump(depth, sort_keys=False))
        shutil.copy(REAL / "camera_owner.yaml", cfg / "camera_owner.yaml")

    return Site(root, cfg_over=over)


def owner_argv(site):
    return ("--imu-device", "d435i", "--depth-config", str(site.cfg / "depth.yaml"),
            "--camera-owner-config", str(site.cfg / "camera_owner.yaml"))


def fake(tmp_path, **kw):
    return {"serial": MOUNT[0], "profile": PROFILE, "approvable": True, "hz": 200,
            "owner_log": str(tmp_path / "owner.jsonl"), **kw}


def owner_events(tmp_path):
    p = tmp_path / "owner.jsonl"
    return [json.loads(x) for x in p.read_text().splitlines()] if p.exists() else []


def _c7(rows):
    got = _events(rows, "imu_c7")
    return got[-1] if got else None


def _ready_without_imu_bypass(c):
    _lease(c)
    _confirm_start(c)
    _bypass(c, "d5_pocket")
    return _register(c)


def _submit(c, reg):
    r = _confirm_pallet(c, reg)
    if r["t"] != "ack":
        return r
    return c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=reg["targets_revision"])


def test_an_approved_owner_imu_arms_and_drives_without_the_imu_bypass(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_without_imu_bypass(c)
            r = _submit(c, reg)
            assert r["t"] == "ack", r
            s = c.wait(lambda s: s["operator_request"] is not None or s["permit"]["state"] == "LATCHED", 120)
            op = s["operator_request"]
            assert op is not None and op["kind"] == "lifted", (s["permit"], s["mission"], s["last_refusal"])
            assert "imu" not in s["bypassed"] and s.get("imu_unqualified") is False, s
            assert c.ask("operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")["t"] == "ack"
            c.wait(lambda s: s["permit"]["state"] == "LATCHED", 60)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        end = _events(rows, "end")[-1]
        assert code == 0, _explain(run)
        assert _c7(rows) == {"t": "imu_c7", "qualified": True, "reason": None}
        assert [e["reason"] for e in end["results"]] == ["s10_lifted"], end
        assert _written_moving(rows) and _motion_bytes(run.writes()) > 0
        diags = _events(rows, "imu_delay_diag")
        assert diags and diags[-1]["final"] is True and diags[-1]["n"] > 0, diags[-1:]
        assert imu_delay_check.check(run.out / "run.jsonl")["verdict"] == "not_exceeded"
        ev = [e["event"] for e in owner_events(tmp_path)]
        assert ev[:3] == ["locked", "started", "attached"] and ev[-3:] == ["detached", "closed", "released"], ev


def test_no_approval_keeps_the_imu_closed_and_nothing_moves(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site", approval=False)
    with operating(mcu_model, tmp_path, site, duration_s=60, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_without_imu_bypass(c)
            _submit(c, reg)
            time.sleep(3.0)
            s = c.status
            assert s.get("imu_unqualified") is True and "imu" not in s["bypassed"], s
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        assert _c7(rows) == {"t": "imu_c7", "qualified": False, "reason": "imu_delay_bound_unapproved"}
        assert _motion_bytes(run.writes()) == 0
        assert [e["event"] for e in owner_events(tmp_path)][-2:] == ["closed", "released"]


def test_a_file_changed_under_the_camera_lock_refuses_the_start(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=30, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, mutate_on_lock=str(site.cfg / "depth.yaml"))) as run:
        code = run.finish(timeout=60)
        end = run.end()
    assert code == 2, _explain(run)
    assert end["end"]["refused"] == ["config_changed_since_prep:depth"], end
    assert _motion_bytes(run.writes()) == 0
    assert [e["event"] for e in owner_events(tmp_path)] == ["locked", "released"]


def test_a_busy_camera_refuses_the_start(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=30, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, busy=True)) as run:
        code = run.finish(timeout=60)
        end = run.end()
    assert code == 2, _explain(run)
    assert len(end["end"]["refused"]) == 1 and "camera_busy" in end["end"]["refused"][0], end
    assert _motion_bytes(run.writes()) == 0


def test_sources_refused_after_the_owner_started_close_it_then_release(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=30, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path), slam_path=tmp_path / "no_bridge.sock") as run:
        code = run.finish(timeout=60)
        end = run.end()
    assert code == 2, _explain(run)
    assert end["end"]["refused"][0].startswith("slam_bridge:"), end
    assert _motion_bytes(run.writes()) == 0
    assert [e["event"] for e in owner_events(tmp_path)] == ["locked", "started", "closed", "released"]


def test_the_owner_lost_while_driving_stops_the_motion_and_disarms(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site")
    lose = tmp_path / "lose"
    with operating(mcu_model, tmp_path, site, duration_s=150, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, lose_file=str(lose))) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_without_imu_bypass(c)
            assert _submit(c, reg)["t"] == "ack"
            give_up = time.monotonic() + 90
            while not _written_moving(run.rows()):
                assert time.monotonic() < give_up, "no moving DRIVE written"
                time.sleep(0.2)
            lose.write_text("")
            c.wait(lambda s: s["permit"]["state"] == "LATCHED", 30)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        lost_ns = [e["ns"] for e in owner_events(tmp_path) if e["event"] == "lost"][0]
        speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued") if q.get("purpose") == "drive"}
        late = [w for w in _events(rows, "frame_written") if w["kind"] == "DRIVE"
                and speed.get(w["seq"]) not in (None, 0.0) and w["written_ns"] > lost_ns + 100_000_000]
        assert late == [], late[:3]  # one tick of slack: nothing moving written after the next ticks
        disarms = [p for p in _events(rows, "permit") if p["event"] in ("disarm", "disarm_asked", "disarmed", "latched")
                   and p["ns"] >= lost_ns]
        assert disarms, _events(rows, "permit")[-6:]
