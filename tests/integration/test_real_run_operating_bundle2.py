"""Refusal bundle 2 on the operating run end to end (docs/plans/2026-12-07-refusal-bundle2-start-placement.md 6, the
operating HIL items): a pallet off the approved placement is driven to with its warnings and the adopted path's view put
on the console before the first moving DRIVE, a placement warning never skips the per-pallet D5 confirmation, an
approach that backs up drives its reverse pieces, and the assembly's nominal-value warnings reach the record, stderr,
real_status.warnings and the preconditions panel."""

from __future__ import annotations

import contextlib
import signal
import time

import pytest
import yaml

pytest.importorskip("websockets")

from test_real_run_operating import (PALLET, OperatingConsole, Site, _confirm_pallet, _events, _explain,  # noqa: E402
                                     _ready_to_submit, operating)
from test_real_run_hil import mcu_model  # noqa: E402,F401


def _register_at(c, pose):
    r = c.ask("pallet_register", pallet_id="P-S10", pose=list(pose))
    assert r["t"] == "ack" and isinstance(r.get("register_serial"), int), r
    return r


def _moving(rows, sign=None):
    speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued") if q.get("purpose") == "drive"}
    out = []
    for w in _events(rows, "frame_written"):
        v = speed.get(w["seq"])
        if w["kind"] == "DRIVE" and v not in (None, 0.0) and (sign is None or (v > 0) == (sign > 0)):
            out.append(w)
    return out


def _wait_rows(run, cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rows = run.rows()
        if cond(rows):
            return rows
        time.sleep(0.3)
    return run.rows()


def _close(run, c):
    with contextlib.suppress(Exception):
        c.close()
    run.bridge.closing()
    return run.finish(signal.SIGINT, timeout=60)


def test_a_pallet_off_the_placement_is_adopted_with_its_warnings_and_view(mcu_model, tmp_path):
    """Plan 6 HIL 1 and 3: the pallet registered 0.05 m short of and 0.12 m beside the approved placement (d 0.13 m)
    -- first submitted without its own confirmation (refused on the per-pallet D5 confirmation), then confirmed and
    submitted: accepted with no ``case_a_placement`` (a typed pose is a placing and the reference from then on, map
    placement D6), adopted with ``case_a_path`` (the path leaves the 0.10 m corridor), the view's record row before the first moving DRIVE's
    first byte, the console shown the path with its breach, and the run's own closing, exit 0. The first refusal
    comes with a confirmation bound to the placement's earlier registration (another revision): the per-pallet D5
    binding.

    The drive to the lift is not part of this test: at this HIL's distance every offset placement makes the planner
    back up (ws1 probe 2026-12-07, eight poses within 0.12 m / 0.12 rad: three refused as
    case_a:approach_reverse_in_d5_lead; the five adopted reversed 1.0-1.75 m and ended on the SLAM stand-in's 1.5 m
    hold before the lift). The
    drive to the lift on an adopted path is the nominal operating HIL's (test_real_run_operating.py); the reverse
    and the gear change at the MCU boundary are tests/unit/live/test_real_loop_bundle2_rear.py."""
    site = Site(tmp_path / "site")
    pose = (PALLET[0] - 0.05, PALLET[1] + 0.12, PALLET[2])
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            first = _ready_to_submit(c)
            assert _confirm_pallet(c, first)["t"] == "ack"  # a confirmation of the placement's own registration
            reg = _register_at(c, pose)
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            # the per-pallet D5 binding: the confirmation names the old revision
            assert r["t"] == "reject" and r["reason"].endswith("operator_start:unconfirmed"), r
            assert not [w for w in _events(run.rows(), "warning") if w["kind"] == "case_a_placement"]
            assert _confirm_pallet(c, reg)["t"] == "ack"
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            assert r["t"] == "ack", r
            # the console's own status carries the adopted path with its breach (Codex impl r1 P2-4: read from the
            # status, the client keeps only the mission part in ``seen``)
            shown = c.wait(lambda s: bool((s.get("case_a_view") or {}).get("breach")), 30)["case_a_view"]
            # some driving on that path: the first moving DRIVE written after the view's row
            c.wait(lambda s: bool(_moving(run.rows())), 60)
        finally:
            code = _close(run, c)
        rows = run.rows()
        warns = _events(rows, "warning")
        # map placement D6 (2026-12-17): a typed pose is a placing, the reference from then on -- no offset to warn of
        assert not [w for w in warns if w["kind"] == "case_a_placement"], warns
        path = [w for w in warns if w["kind"] == "case_a_path"]
        assert path and any(x.endswith("_outside_corridor") for x in path[0]["reasons"]), warns
        assert path[0]["max_off_m"] > path[0]["half_m"]
        mid = path[0]["mission_id"]
        pub = [x for x in _events(rows, "case_a_view_published") if x["mission_id"] == mid]
        moving = _moving(rows)
        assert pub and moving, _explain(run)
        assert pub[0]["mono_ns"] < (moving[0]["first_byte_ns"] or moving[0]["written_ns"]), (pub[0], moving[0])
        assert shown["mission_id"] == mid and len(shown["poses"]) > 1
        assert code == 0, _explain(run)


def test_an_approach_that_backs_up_is_adopted_with_its_warning_and_shown(mcu_model, tmp_path):
    """Plan 6 HIL 1b: a pallet registered 0.9 m beside the approved placement -- the operating run adopts an approach
    that backs up (forward 1.75 m, reverse 2.5 m, forward 1.35 m on this geometry) with a ``case_a_path`` warning
    carrying ``approach_reverse`` and ``reverse_m``, and the console's status carries that path with its reverse
    piece. Closer offsets put the reverse inside the D5 lead and stay refused (``case_a:approach_reverse_in_d5_lead``,
    ws1 probe 2026-12-07: five of eight poses). The HIL's SLAM stand-in ends a mission past its 1.5 m hold, before
    this path's first reverse (Codex impl r4 P2), so the reverse DRIVEs, the zero at the gear change and the reverse
    held on an occupied or unseen rear are shown at the MCU boundary on the real layer instead:
    tests/unit/live/test_real_loop_bundle2_rear.py."""
    site = Site(tmp_path / "site")
    pose = (PALLET[0], PALLET[1] + 0.9, PALLET[2])
    with operating(mcu_model, tmp_path, site, duration_s=180) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            _ready_to_submit(c)
            reg = _register_at(c, pose)
            assert _confirm_pallet(c, reg)["t"] == "ack"
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            assert r["t"] == "ack", r
            shown = c.wait(lambda s: any(p[2] < 0 for p in (s.get("case_a_view") or {}).get("poses") or ()),
                           60)["case_a_view"]
        finally:
            code = _close(run, c)
        rows = run.rows()
        path = [w for w in _events(rows, "warning") if w["kind"] == "case_a_path"]
        assert path and "case_a:approach_reverse" in path[0]["reasons"] and path[0]["reverse_m"] > 2.0, _explain(run)
        assert shown["mission_id"] == path[0]["mission_id"] and shown["breach"], shown
        assert code == 0, _explain(run)


def _nominal(cfg):
    lidar = yaml.safe_load((cfg / "lidar.yaml").read_text())
    lidar["mount"]["measured"] = False
    (cfg / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))
    veh = yaml.safe_load((cfg / "vehicle.yaml").read_text())
    veh["wheel_radius"]["provenance"]["measured"] = False
    veh["wheel_counts"]["left"]["provenance"]["measured"] = False
    (cfg / "vehicle.yaml").write_text(yaml.safe_dump(veh, sort_keys=False))


def test_the_assembly_warnings_reach_the_record_stderr_the_status_and_the_panel(mcu_model, tmp_path):
    """Plan 6 HIL 4: the LiDAR mount and two C12 accuracy keys unmeasured -- the run is assembled; the record's
    ``precondition_warnings`` row with the applied values, one stderr line each, one ``precondition_unmeasured`` each
    on real_status.warnings, and the panel shows C5 and C12 as warned (not passed)."""
    site = Site(tmp_path / "site", cfg_over=_nominal)
    with operating(mcu_model, tmp_path, site, duration_s=60) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            s = c.wait(lambda s: len([w for w in s.get("warnings") or () if w["kind"] == "precondition_unmeasured"]) == 3,
                       20)
            pre = s["preconditions"]
        finally:
            code = _close(run, c)
        keys = [("lidar", "mount"), ("vehicle", "wheel_counts.left"), ("vehicle", "wheel_radius")]
        rows = run.rows()
        (row,) = _events(rows, "precondition_warnings")
        got = sorted((w["file"], w["key"]) for w in row["warnings"])
        assert got == sorted(keys), row
        applied = {(w["file"], w["key"]): w["applied"] for w in row["warnings"]}
        assert set(applied[("lidar", "mount")]) == {"xyz_m", "yaw_deg"}
        assert isinstance(applied[("vehicle", "wheel_radius")], list) and applied[("vehicle", "wheel_counts.left")] > 0
        for f, k in keys:
            c_ = "C5" if f == "lidar" else "C12"
            assert f"precondition_warning:{c_}:{f}:{k}" in run.stderr, run.stderr[-2000:]
        assert sorted((w["file"], w["key"]) for w in pre["warned"]) == sorted(keys)
        assert "C5" not in pre["passed"] and "C12" not in pre["passed"] and "C1" in pre["passed"]
        assert code == 0, _explain(run)




def test_a_start_25_cm_before_the_pallet_backs_off_and_comes_in(mcu_model, tmp_path):
    """docs/plans/2026-12-17-gap-correction.md: where the truck was stopped to tape the gaps it is started again. The
    first plan's reverse (0.6 m) ends inside the D5 lead, so it is planned once more with the straight past the lead
    (``known_approach_lead_retry``): it is adopted, told on the console five seconds before the ARM, and the truck rolls
    back that far and then forward. It needs 1.1 m of surveyed floor behind the rear axle (the overhang is 0.17 m)."""
    site = Site(tmp_path / "site", bounds=[-1.5, 6.0, -2.5, 2.5])
    pose = (1.84, 0.0, 0.0)  # its face 25 cm before the tips (1.29 + 0.25 + 0.6 / 2)
    with operating(mcu_model, tmp_path, site, duration_s=180) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        xs = []  # the odometry's forward travel along +x, read off the console's status

        def rolled(cond, timeout):
            end = time.monotonic() + timeout
            while time.monotonic() < end and c.status.get("mission", {}).get("status") != "idle":
                at = ((c.status.get("map") or {}).get("pose") or {}).get("x_m")
                if at is not None:
                    xs.append(at)
                if xs and cond(xs):
                    return True
                time.sleep(0.05)
            return False

        try:
            _ready_to_submit(c)
            reg = _register_at(c, pose)
            assert _confirm_pallet(c, reg)["t"] == "ack"
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            assert r["t"] == "ack", r
            c.wait(lambda s: s["mission"]["status"] == "running", 60)
            done = rolled(lambda v: min(v) < -0.75 and v[-1] > min(v) + 0.2, 110)
        finally:
            code = _close(run, c)
        rows = run.rows()
        path = [w for w in _events(rows, "warning") if w["kind"] == "case_a_path"]
        assert path and "case_a:approach_reverse" in path[0]["reasons"], _explain(run)
        assert path[0]["planned_again"] is True, path[0]
        assert path[0]["reverse_m"] == pytest.approx(0.86, abs=0.1), path[0]
        assert done and min(xs) == pytest.approx(-path[0]["reverse_m"], abs=0.1), (min(xs), xs[-1], path[0], _explain(run))
        shown = _events(rows, "case_a_view_published")
        arm = [w for w in _events(rows, "frame_written") if w["kind"] == "ARM"]
        assert shown and arm and (arm[0]["written_ns"] - shown[0]["mono_ns"]) / 1e9 >= 5.0, (shown[:1], arm[:1])
        back, ahead = _moving(rows, -1), _moving(rows, 1)
        assert back and ahead and back[0]["written_ns"] < ahead[0]["written_ns"], _explain(run)
        assert code == 0, _explain(run)
