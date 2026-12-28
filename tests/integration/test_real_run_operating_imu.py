"""The operating REAL run with the D435i owner's IMU (5b-2b; design 2026-12-03-p3-calibrate-d435i-owner.md 3, the
5b-2 plan step 7), end to end on the MCU model as tests/integration/test_real_run_operating.py runs it, with the
owner faked in the child (tests/integration/fake_d435i_owner.py): its camera lock, start, close and release logged,
its face streaming level 200 Hz samples.

- an engineering approval for the opened capture, the level reference for this device and mount -> C7 qualifies the
  IMU: ARM and moving DRIVEs **without the imu bypass**, the delay diagnostics recorded and checked; the same from
  what ``real_calibrate imu-stand`` writes with no camera mount measured;
- no approval -> C7 closed (``imu_delay_bound_unapproved``): ARM and DRIVE 0 bytes;
- a file the owner reads changed while the run holds the camera -> ``config_changed_since_prep``, 0 bytes;
- the camera held elsewhere -> ``camera_busy``, 0 bytes;
- the owner lost while driving -> no further moving DRIVE, DISARM;
- the sources refused after the owner started -> the owner closed, then its lock released;
- C7 refusals end to end (Codex 5b-2b r1 P2-4, r2): a remount, the opened device another, the level reference
  missing, the mount unmeasured, a bound over the 50 ms budget behind a widened watch, the opened profile's readback
  another or not approvable -> the reason recorded, 0 bytes;
- the loss also raised right after the read's 64th item (its cap) and with the queue lock held by the owner's
  thread: the watch's own stop (before the lock is released) and its DISARM written before the closing;
- the real ``invalidate-mount`` while the run holds the camera -> camera_busy, depth.yaml unchanged; run after prep and
  before the lock -> ``config_changed_since_prep:depth``.

CPU: as the other operating runs, 4 CPUs or more."""

from __future__ import annotations

import contextlib
import json
import os
import shutil
import signal
import sys
import time

import pytest
import yaml

pytest.importorskip("websockets")

from test_real_run_operating import (BOUND, REAL, REPO, OperatingConsole, Site, _bypass, _confirm_pallet,  # noqa: E402
                                     _confirm_start, _events, _explain, _lease, _motion_bytes, _register,
                                     _written_moving, operating)
from test_real_run_hil import first_stop, its_disarm, mcu_model  # noqa: E402,F401

sys.path.insert(0, str(REPO / "tools"))
import imu_delay_check  # noqa: E402

PROFILE = "ab" * 32
MOUNT = ("SN-D435I-E2E", "0123456789ab")
# The rig's IMU watch limits (the watch itself unchanged): a sample's interval is [receipt - B, receipt], so under the
# shipped gap_max_s 0.1 and B 0.03 two receipts 70 ms apart trip watch_imu_gap. The fake owner's thread shares the
# run's CPUs on the wall clock and, in a loaded full run, delivered one late in every run since #754 (lead
# 2026-12-06). gap_max_s <= max_age_s and hold_s 0.3 > gap_max_s, as ImuConfig requires. Not covered: a receipt gap
# past the source's own receive_gap_s (config/real/imu.yaml) starts a new generation, which is watch_imu_gap at once.
RIG_IMU_GAP_MAX_S = 0.2
RIG_IMU_MAX_AGE_S = 0.25


def owner_site(root, *, approval=True, serial=MOUNT[0], level_sha=MOUNT[1], level=True, measured=True, bound=0.03,
               watch_gap=RIG_IMU_GAP_MAX_S, stand=False, as_shipped=False, also=None, **site_kw):
    """``as_shipped``: the truck's own stand (2026-12-28) and its watch's own limits, only the device's names the rig's. ``also``: another change of the configuration folder. ``stand``: as ``real_calibrate imu-stand`` leaves the files with no camera mount measured."""
    def over(cfg):
        imu = yaml.safe_load((cfg / "imu.yaml").read_text())
        assert not as_shipped or imu["timing"]["basis"] == "stand" and imu["timing"]["delay_bound_s"]
        own = dict(imu["timing"], applies_to={"profile_sha256": PROFILE})
        imu["timing"].update(delay_bound_s=bound, measured=False, basis=None, decision_id=None, basis_doc=None,
                             applies_to={"profile_sha256": None})
        if approval:
            imu["timing"].update(basis="engineering", decision_id="D-IMU-E2E", basis_doc=BOUND,
                                 applies_to={"profile_sha256": PROFILE})
        if stand:
            imu["timing"].update(basis="stand", decision_id="real_calibrate:imu-stand:0123456789ab")
        if as_shipped:
            imu["timing"] = own
        (cfg / "imu.yaml").write_text(yaml.safe_dump(imu, sort_keys=False))
        watch = yaml.safe_load((cfg / "safety_watch.yaml").read_text())
        if level:
            watch["imu"]["level_ref_for"] = {"serial": serial, "mount_record": "unmeasured" if stand else level_sha}
        else:
            watch["imu"].pop("level_ref_for", None)
        if stand:  # one stand's: its reference names the record the approval names
            watch["imu"]["provenance"]["source"] = imu["timing"]["decision_id"]
        if not as_shipped:
            watch["imu"]["max_age_s"] = RIG_IMU_MAX_AGE_S
            watch["imu"]["gap_max_s"] = watch_gap
        (cfg / "safety_watch.yaml").write_text(yaml.safe_dump(watch, sort_keys=False))
        # edited as text: the shipped one-line values stay one-line, so real_calibrate's patch_config can rewrite
        # them (invalidate-mount refuses a block mapping with not_a_line_value)
        text = (REAL / "depth.yaml").read_text()
        if stand:
            (cfg / "depth.yaml").write_text(text)
            assert yaml.safe_load(text)["mount"]["record"] == {"serial": None, "sha12": None}
            shutil.copy(REAL / "camera_owner.yaml", cfg / "camera_owner.yaml")
            return
        for old, new in (("  measured: false\n  # where a camera riding", f"  measured: {str(measured).lower()}\n"
                          "  # where a camera riding"),
                         ("  record: {serial: null, sha12: null}", f"  record: {{serial: {serial}, sha12: '{MOUNT[1]}'}}")):
            assert text.count(old) == 1, old
            text = text.replace(old, new)
        (cfg / "depth.yaml").write_text(text)
        depth = yaml.safe_load(text)["mount"]
        assert depth["measured"] is measured and depth["record"] == {"serial": serial, "sha12": MOUNT[1]}
        shutil.copy(REAL / "camera_owner.yaml", cfg / "camera_owner.yaml")

    return Site(root, cfg_over=over if also is None else (lambda cfg: (over(cfg), also(cfg))), **site_kw)


def owner_argv(site):
    return ("--imu-device", "d435i", "--depth-config", str(site.cfg / "depth.yaml"),
            "--camera-owner-config", str(site.cfg / "camera_owner.yaml"))


def fake(tmp_path, **kw):
    from forklift_core.sensors import device_lock

    level = yaml.safe_load((REAL / "safety_watch.yaml").read_text())["imu"]["level_ref"]
    return {"gravity": [9.81 * float(v) for v in level], "serial": MOUNT[0], "profile": PROFILE, "approvable": True, "hz": 200,
            "owner_log": str(tmp_path / "owner.jsonl"), "lock_root": device_lock.RUN_USER_ROOT, **kw}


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


@pytest.mark.parametrize("basis", ["engineering", "stand"])
def test_an_approved_owner_imu_arms_and_drives_without_the_imu_bypass(mcu_model, tmp_path, basis):
    site = owner_site(tmp_path / "site", stand=basis == "stand")
    with operating(mcu_model, tmp_path, site, duration_s=150, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_without_imu_bypass(c)
            r = _submit(c, reg)
            assert r["t"] == "ack", r
            s = c.wait(lambda s: s["operator_request"] is not None or s["permit"]["state"] == "LATCHED", 120)
            assert s["operator_request"] is None and [q["kind"] for q in s["self_checks"]] == ["lifted"], \
                (s["permit"], s["mission"], s["last_refusal"], s["operator_request"])
            assert "imu" not in s["bypassed"] and s.get("imu_unqualified") is False, s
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


@pytest.mark.parametrize("how", ["once", "always"])
def test_samples_received_late_as_the_mission_starts_do_not_keep_it_from_going(mcu_model, tmp_path, how):
    """The truck, 2026-12-28 (three starts of three): one sample received 0.12 s late as a mission starts, under the truck's
    own bound and limits; then every sample so late from there on."""
    site, late = owner_site(tmp_path / "site", stand=True, as_shipped=True), tmp_path / "late"
    with operating(mcu_model, tmp_path, site, duration_s=150, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, late_file=str(late), late_ms=120)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_without_imu_bypass(c)
            late.write_text(how)
            r = _submit(c, reg)
            assert r["t"] == "ack", r
            s = c.wait(lambda s: s["self_checks"] or s["permit"]["state"] == "LATCHED", 120)
            assert [q["kind"] for q in s["self_checks"]] == ["lifted"], (s["permit"], s["mission"], s["last_refusal"])
            assert s["imu_off"] == (None if how == "once" else "imu_no_baseline") and "imu" not in s["bypassed"], s
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        assert code == 0, _explain(run)
        assert [e["reason"] for e in _events(rows, "end")[-1]["results"]] == ["s10_lifted"]
        assert [e["how"] for e in owner_events(tmp_path) if e["event"] == "late"] == [how]
        diag = _events(rows, "imu_delay_diag")[-1]
        warned = [w["kind"] for w in _events(rows, "warning") if w["kind"] in ("imu_watch_off", "board_let_go", "arm_retry")]
        print("LATE", json.dumps({"how": how, "diag": diag, "warned": warned}))
        assert diag["stopped"] is None and diag["late_n"] >= 1 and diag["apart"] is (how == "always")
        assert ("imu_watch_off" in warned) is (how == "always")
        assert imu_delay_check.check(run.out / "run.jsonl")["verdict"] == ("not_exceeded" if how == "once" else "exceeded")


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


@pytest.mark.parametrize("lose_at", [None, "cap", "lock"])
def test_the_owner_lost_while_driving_stops_the_motion_and_disarms(mcu_model, tmp_path, lose_at):
    """``lose_at``: None between two samples; "cap" inside the loop's read right after its 64th item (the read's cap,
    200 samples queued); "lock" with the source's queue lock held for 600 ms by the owner's thread -- the stop must
    come without waiting for it (Codex 5b-2b r2-r3 P2)."""
    site = owner_site(tmp_path / "site")
    lose = tmp_path / "lose"
    with operating(mcu_model, tmp_path, site, duration_s=150, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, lose_file=str(lose), lose_at=lose_at)) as run:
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
        oev = owner_events(tmp_path)
        if lose_at == "cap":
            assert [e["items"] for e in oev if e["event"] == "cap_reached"] == [64], oev[-5:]
        lost_ns = [e["ns"] for e in oev if e["event"] == "lost"][0]  # taken before the probe was set
        # the watch's own stop on the loss (``watch:`` at the tick start, ``first_byte:send:watch:`` at the gate),
        # and the DISARM that stop asked written before the closing began (end.closing_started_ns)
        d = first_stop(rows, r"watch_imu_gap", lost_ns)
        # within 300 ms of the probe: with the lock held for 600 ms, a read that waited on it could not be in time
        assert d["ns"] - lost_ns < 300_000_000, (d, lost_ns)
        if lose_at == "lock":
            released = [e["ns"] for e in oev if e["event"] == "lock_released"][0]
            assert d["ns"] < released, (d, released)
        end_row = _events(rows, "end")[-1]
        assert end_row.get("record_incomplete") is None, end_row  # judged on a whole record only (Codex r5 P2)
        # the first tick started after the loss decides the stop -- with the cap, the very tick whose read raised it
        # (its start before the loss), not the next one after a ``wait:imu_backlog`` (Codex r4-r5 P2)
        nxt = min(t["ns"] for t in _events(rows, "tick") if t["ns"] >= lost_ns)
        if lose_at == "cap":
            assert d["tick_ns"] <= lost_ns, (d, lost_ns)
        else:
            assert d["tick_ns"] <= nxt, (d, lost_ns, nxt)
        closing = end_row.get("closing_started_ns")
        assert closing is not None and closing > d["ns"], closing
        its_disarm(rows, d, closing)
        # asked in the deciding tick itself, not a tick later (the permit notes the ask at its tick's start; r6 P2)
        asks = [p for p in _events(rows, "permit") if p["event"] == "disarm_asked" and p["reason"] == d["reason"]
                and p["ns"] >= d["tick_ns"]]
        assert asks[0]["ns"] == d["tick_ns"], (asks[0], d)
        speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued")}  # every booked DRIVE, any purpose
        # nothing moving written from the first tick after the loss on -- with the cap, from the loss in that tick's
        # read; a DRIVE whose speed the record does not give counts as moving
        after = lost_ns if lose_at == "cap" else nxt
        late = [w for w in _events(rows, "frame_written") if w["kind"] == "DRIVE"
                and speed.get(w["seq"]) != 0.0 and w["written_ns"] >= after]
        assert late == [], late[:3]


def _refused_c7_run(mcu_model, tmp_path, site, fake_cfg):
    with operating(mcu_model, tmp_path, site, duration_s=60, extra_argv=owner_argv(site), fake_owner=fake_cfg) as run:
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
    return run


@pytest.mark.parametrize("case, site_kw, fake_kw, reason", [
    ("remount", {"level_sha": "ffffffffffff"}, {}, "imu_level_ref_not_for_device"),
    ("another_device", {}, {"serial": "SN-D435I-OTHER"}, "imu_level_ref_not_for_device"),
    ("level_missing", {"level": False}, {}, "imu_level_ref_not_for_device"),
    ("mount_unmeasured", {"measured": False}, {}, "imu_level_ref_not_for_device"),
    ("over_budget", {"bound": 0.046, "watch_gap": 0.06}, {}, "imu_profile_unfit"),
    ("profile_readback_other", {}, {"profile": "cd" * 32}, "imu_delay_bound_not_for_profile"),
    ("not_approvable", {}, {"approvable": False}, "imu_delay_bound_not_for_profile"),
])
def test_a_c7_refusal_is_recorded_and_nothing_moves(mcu_model, tmp_path, case, site_kw, fake_kw, reason):
    site = owner_site(tmp_path / "site", **site_kw)
    run = _refused_c7_run(mcu_model, tmp_path, site, fake(tmp_path, **fake_kw))
    rows = run.rows()
    assert _c7(rows) == {"t": "imu_c7", "qualified": False, "reason": reason}, case
    assert _motion_bytes(run.writes()) == 0
    assert [e["event"] for e in owner_events(tmp_path)][-2:] == ["closed", "released"]


def _calibrate_paths(site, tmp_path):
    import real_calibrate as rc

    return rc.Paths(depth=site.cfg / "depth.yaml", watch=site.cfg / "safety_watch.yaml", lidar=site.cfg / "lidar.yaml",
                    vehicle=site.cfg / "vehicle.yaml", s10=site.record, records=tmp_path / "records")


def test_invalidate_mount_while_the_run_holds_the_camera_is_refused(mcu_model, tmp_path, capsys):
    import real_calibrate as rc

    serial = f"SN-E2E-{os.getpid()}"  # its own lock file: parallel workers do not share it
    site = owner_site(tmp_path / "site", serial=serial)
    with operating(mcu_model, tmp_path, site, duration_s=60, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, serial=serial, real_lock=True)) as run:
        assert run.wait_console() is not None, _explain(run)
        give_up = time.monotonic() + 60  # the console line follows the 5b hold; the owner's log says so explicitly
        while "attached" not in [e["event"] for e in owner_events(tmp_path)]:
            assert time.monotonic() < give_up, (owner_events(tmp_path), _explain(run))
            time.sleep(0.1)
        before = (site.cfg / "depth.yaml").read_bytes()
        try:
            capsys.readouterr()
            assert rc.main(["invalidate-mount", "--serial", serial], paths=_calibrate_paths(site, tmp_path)) == 2
            assert "refused: camera_busy" in capsys.readouterr().err  # refused by the run's lock, nothing else
            assert (site.cfg / "depth.yaml").read_bytes() == before
        finally:
            run.bridge.closing()
            run.finish(signal.SIGINT, timeout=60)
    assert _c7(run.rows()) == {"t": "imu_c7", "qualified": True, "reason": None}
    assert [e["event"] for e in owner_events(tmp_path)][-1] == "released"
    assert rc.main(["invalidate-mount", "--serial", serial], paths=_calibrate_paths(site, tmp_path)) == 0  # free now


def test_invalidate_mount_between_prep_and_the_lock_refuses_the_start(mcu_model, tmp_path):
    serial = f"SN-E2E-{os.getpid()}"
    site = owner_site(tmp_path / "site", serial=serial)
    inv = {"cfg": str(site.cfg), "s10": str(site.record), "records": str(tmp_path / "records")}
    with operating(mcu_model, tmp_path, site, duration_s=30, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, serial=serial, real_lock=True, invalidate_before_lock=inv)) as run:
        code = run.finish(timeout=60)
        end = run.end()
    ev = owner_events(tmp_path)
    assert [e.get("code") for e in ev if e["event"] == "invalidated"] == [0], ev
    assert code == 2, _explain(run)
    assert end["end"]["refused"] == ["config_changed_since_prep:depth"], end
    assert _motion_bytes(run.writes()) == 0
    assert [e["event"] for e in ev] == ["invalidated", "locked", "released"]


# --- PR-c2 "two results, in order" under failures (Codex PR-c2 impl round 2 P2) ------------------------------------
@pytest.mark.parametrize("case, fake_kw, run_kw, want", [
    ("camera_close", {"close_fails": True}, {}, (1, "camera_close_failed")),
    ("record_close", {}, {"record_close_fails": True}, (3, "record_incomplete")),
])
def test_a_failed_close_is_the_final_verdict_the_console_is_shown_and_the_exit(mcu_model, tmp_path, case, fake_kw,
                                                                                run_kw, want):
    """The camera that will not close (exit 1, its lock kept) and the run record not written whole (exit 3) come
    after the body's own clean verdict: the console still gets the one ``real_final``, last, equal to the CLI's exit."""
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=60, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, **fake_kw), **run_kw) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            c.wait(lambda s: True, 30)  # the session's first status: the console is up
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        finally:
            with contextlib.suppress(Exception):
                c.close()
    assert code == want[0], (case, _explain(run))
    assert c.final is not None and (c.final["exit"], c.final["verdict"]) == want, c.final
    kinds = [k for k, _ in c.seen]
    assert kinds[-1] == "final" and kinds.count("final") == 1, kinds[-5:]
    if case == "camera_close":
        assert [e["event"] for e in owner_events(tmp_path)][-2:] == ["closed", "close_failed"]


# --- #27: one hardware reset when a stream never starts (lead 2026-12-07) -------------------------------------------
def test_a_silent_stream_at_the_start_is_reset_once_and_the_run_goes_on(mcu_model, tmp_path):
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=60, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, first_missing=[["g", "a"], []])) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:  # the console's preconditions carry it first (user 2026-12-08: the reason on top)
            st = c.wait(lambda s: (s.get("preconditions") or {}).get("camera") is not None, 30)
        finally:
            with contextlib.suppress(Exception):
                c.close()
        run.bridge.closing()
        run.finish(signal.SIGINT, timeout=60)
    ev = [e["event"] for e in owner_events(tmp_path)]
    assert ev.index("reset") < ev.index("locked", ev.index("reset")), ev  # closed, reset, then a fresh lock
    assert ev.count("locked") == 2, ev
    warn = [r for r in run.rows() if r.get("t") == "warning" and r.get("kind") == "camera_reset"]
    assert len(warn) == 1 and warn[0]["missing"] == ["g", "a"] and warn[0]["still_missing"] == [], warn
    assert st["preconditions"]["camera"] == {"missing": ["g", "a"], "still_missing": [], "why": None,
                                             "camera_off": False, "imu_off": False, "recognition_off": False}


def test_a_reset_that_fails_leaves_the_camera_off_and_the_run_goes_on(mcu_model, tmp_path):
    """Codex #27 r1 P2-3: no refusal -- the console opens, C7 reads the camera off as unqualified (the autonomy stays
    off), recognition is off with the reason; the serial's lock is released by the failed reset."""
    site = owner_site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=60, extra_argv=owner_argv(site),
                   fake_owner=fake(tmp_path, first_missing=[["g"]], reset_fails=True)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            st = c.wait(lambda s: (s.get("preconditions") or {}).get("camera") is not None, 30)
        finally:
            with contextlib.suppress(Exception):
                c.close()
        run.bridge.closing()
        run.finish(signal.SIGINT, timeout=60)
    rows = run.rows()
    warn = [r for r in rows if r.get("t") == "warning" and r.get("kind") == "camera_reset"]
    assert len(warn) == 1 and "not back within" in warn[0]["why"], warn
    c7 = [r for r in rows if r.get("t") == "imu_c7"]
    assert c7 and c7[0]["qualified"] is False and c7[0]["reason"].startswith("camera_reset:"), c7
    feed = [r for r in rows if r.get("t") == "recognition_feed"]
    assert feed and feed[0]["on"] is False and feed[0]["reason"].startswith("camera_reset:"), feed
    cam = st["preconditions"]["camera"]
    assert cam["camera_off"] and cam["imu_off"] and cam["recognition_off"] and "not back within" in cam["why"], cam
