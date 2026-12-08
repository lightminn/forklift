"""The operating unlock U2b (docs/plans/2026-11-26-real-operating-assembly.md 2.8, C6): the operating REAL preparation
finds its map bundle through the registry by the site record and the one odometry model, reads the row's survey report
under the bundle root by its hash, and refuses -- never bypassably -- a report that does not bind the files this run
reads; the LiDAR calibration the layer and the scan source take is parsed from the bytes hashed at the start."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from forklift_core.live import real_run as rr
from forklift_core.live import real_site as rsite
from forklift_core.live.real_assembly import AssemblyRefused
from forklift_core.localization import slam_map as sm
from forklift_core.live.real_site import REAL_ENCODER_MODEL
from forklift_core.plant.real_vehicle import chassis_model_path, load_real_vehicle
from test_real_run import InlineJobs

REPO = rr.REPO
MS = 1_000_000
START = 10_000 * MS


def sha(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _bundle(root):
    folder = root / "site_bundle"
    folder.mkdir()
    data = np.zeros((50, 70), np.int8)
    (folder / "map.posegraph").write_bytes(b"graph")
    (folder / "map.data").write_bytes(b"data")
    np.savez(folder / "grid.npz", data=data, origin=np.asarray((-1.0, -2.5, 0.0)), resolution_m=0.1)
    hashes = {name: sm.file_sha256(folder / name) for name in sm.BUNDLE_FILES}
    map_id = sm.map_id_of(hashes)
    (folder / "manifest.json").write_text(json.dumps({"format": sm.FORMAT, "map_id": map_id, "files": hashes}))
    return folder, map_id


FIT_SHA = "b" * 64


def bound_blocks(map_id) -> dict:
    """A judgement-2 report's checks, every one passed on ``map_id`` and bound to the report's fit."""
    return {"judgement": 2, "reasons": [], "fixed_objects_sha256": "c" * 64,
            "fit": {"sha256": FIT_SHA, "ok": True, "transform": [0.0, 0.0, 0.0], "origin_rear": [0.0, 0.0, 0.0],
                    "limits": {"position_m": 0.10, "yaw_rad": 0.0873}},
            "site_check": {"points": 3, "map_id": map_id, "fit_sha256": FIT_SHA, "problems": [],
                           "position_max_m": 0.02, "yaw_max_rad": 0.01, "limits": {"position_m": 0.10, "yaw_rad": 0.05},
                           "loo": {"ok": True, "position_max_m": 0.02, "yaw_max_rad": 0.01},
                           "direct": {"ok": True, "position_max_m": 0.01, "yaw_max_rad": 0.01},
                           "start": {"ok": True, "position_m": 0.0, "yaw_rad": 0.0,
                                     "limits": {"position_m": 0.10, "yaw_rad": 0.0873}}},
            "l4": {"verdict": "pass", "stage": "run", "reason": None, "map_id": map_id},
            "erase": {"verdict": "pass", "reasons": [], "map_id": map_id, "fixed_objects_sha256": "c" * 64,
                      "evidence": {"mask_sha256": "d" * 64, "final_map_id": map_id, "inputs": {"mask.json": "e" * 64},
                                   "two_percent": {"kind": "first_fit", "map_id": "f" * 64}, "alignment": None,
                                   "supplement": None}}}


def make_site(tmp_path, *, report_over=None, row_over=None, rows=None):
    """A registered site: (RunPaths for the operating run, the pieces)."""
    root = tmp_path / "bundles"
    root.mkdir(parents=True)
    folder, map_id = _bundle(root)
    d = yaml.safe_load((REPO / "config/real/s10a.yaml").read_text())
    d.update(map_id=map_id, check_pallet_pose=[3.0, 0.0, 0.0])
    d["pallet"].update(depth_m=0.6, width_m=0.4, surface_m=0.0)
    d["destination"].update(surface_m=0.0)
    s10a = tmp_path / "s10a.yaml"
    s10a.write_text(yaml.safe_dump(d))
    record = tmp_path / "site_record.yaml"
    record.write_text("site: test hall\n")
    vehicle = REPO / "config/real/vehicle.yaml"
    urdf = chassis_model_path(vehicle).parent / "forklift.urdf"
    rear_offset = rr.chassis_reference(urdf)[1]
    x, y, yaw = (float(v) for v in d["start_rear"])
    start_base = [x + rear_offset * math.cos(yaw), y + rear_offset * math.sin(yaw), yaw]
    report = {"kind": "site_survey/1", "ok": True, "site": "test hall", "site_record_sha256": sha(record),
              "map_id": map_id, "encoder_model": REAL_ENCODER_MODEL, "start_pose": start_base,
              "config_sha256": {"lidar": sha(REPO / "config/real/lidar.yaml"), "chassis": sha(urdf)},
              "vehicle_calibration_id": load_real_vehicle(vehicle).calibration_id, "raw": [],
              "zone": list(d["bounds"]), **bound_blocks(map_id)}
    report.update(report_over or {})
    report = {k: v for k, v in report.items() if not (k in ("l4", "erase") and v is None)}  # None: field left out
    rpath = folder / "site_survey_report.json"
    rpath.write_text(json.dumps(report))
    row = {"name": "hall", "site": "test hall", "site_record_sha256": sha(record),
           "survey_report": {"path": "site_bundle/site_survey_report.json", "sha256": sha(rpath)},
           "encoder_model": REAL_ENCODER_MODEL, "folder": folder.name, "map_id": map_id, "start_pose": start_base,
           "start_relocalizable": False, "start_reloc_evidence": None, "s10a_sha256": sha(s10a)}
    row.update(row_over or {})
    registry = tmp_path / "registry.yaml"
    registry.write_text(yaml.safe_dump({"bundles": rows if rows is not None else [row]}))
    paths = rr.RunPaths(s10a=s10a, hil=False, site_record=record, registry=registry, bundle_root=root)
    return paths, {"row": row, "report": report, "folder": folder, "map_id": map_id, "record": record, "root": root}


def prepare(paths, **kw):
    return rr.prepare_run(paths, clock=lambda: START, jobs_factory=InlineJobs, **kw)


def refused(paths, **kw) -> list:
    with pytest.raises(AssemblyRefused) as err:
        prepare(paths, **kw)
    return err.value.reasons


def test_a_registered_site_gives_the_bundle_the_report_and_the_hashes(tmp_path):
    paths, p = make_site(tmp_path)
    prep = prepare(paths)
    assert prep.map_id == p["map_id"] and prep.site is not None and prep.site.bundle == p["folder"].resolve()
    assert prep.hashes["site_record"] == sha(p["record"]) and prep.hashes["registry"] == sha(paths.registry)
    assert prep.hashes["site_report"] == p["row"]["survey_report"]["sha256"]
    assert prep.lidar is not None  # the one LiDAR calibration of the run


def test_a_bundle_given_by_hand_is_refused(tmp_path):
    paths, p = make_site(tmp_path)
    paths.map_bundle = p["folder"]
    assert refused(paths) == ["precondition:site_bundle:map_bundle_by_hand"]


@pytest.mark.parametrize("field, why", [("site_record", "site_record_unset"), ("bundle_root", "bundle_root_unset")])
def test_an_unset_site_record_or_bundle_root_is_refused(tmp_path, field, why):
    paths, _ = make_site(tmp_path)
    setattr(paths, field, None)
    assert refused(paths) == [f"precondition:site_bundle:{why}"]


def test_no_row_for_this_site_record_or_model(tmp_path):
    paths, p = make_site(tmp_path)
    p["record"].write_text("site: another hall\n")
    assert refused(paths) == ["precondition:site_bundle:no_row"]
    paths, _ = make_site(tmp_path / "b", row_over={"encoder_model": "team_spec_quantized"})
    assert refused(paths) == ["precondition:site_bundle:no_row"]  # a survey made with another odometry model


def test_two_rows_and_a_malformed_registry(tmp_path):
    paths, p = make_site(tmp_path)
    paths.registry.write_text(yaml.safe_dump({"bundles": [p["row"], dict(p["row"], name="again")]}))
    assert refused(paths) == ["precondition:site_bundle:two_rows"]
    paths.registry.write_text("bundles: 5\n")
    assert refused(paths) == ["precondition:site_bundle:registry_unreadable:shape"]
    paths.registry.write_text("bundles: [\n")
    assert refused(paths)[0].startswith("precondition:site_bundle:registry_unreadable:")


@pytest.mark.parametrize("over, why", [
    ({"folder": "../elsewhere"}, "row_folder"), ({"folder": "a/b"}, "row_folder"), ({"folder": ".."}, "row_folder"),
    ({"survey_report": {"path": "site_bundle/site_survey_report.json", "sha256": "0" * 64}}, "report_sha"),
    ({"survey_report": {"path": "../outside.json", "sha256": "0" * 64}}, "row_report_outside_root"),
    ({"survey_report": None}, "row_report"),
])
def test_the_row_points_only_inside_the_bundle_root_at_the_report_it_hashed(tmp_path, over, why):
    paths, _ = make_site(tmp_path, row_over=over)
    assert refused(paths) == [f"precondition:site_bundle:{why}"]


@pytest.mark.parametrize("over, which", [
    ({"config_sha256": {"lidar": "0" * 64, "chassis": None}}, ["lidar", "chassis"]),
    ({"vehicle_calibration_id": "0" * 16}, ["vehicle_calibration"]),
])
def test_settings_changed_since_the_survey_are_warnings(tmp_path, over, which):
    """Warn-not-refuse plan 1.2: the map opens on changed lidar / chassis / calibration files; only its error grows."""
    paths, _ = make_site(tmp_path, report_over=over)
    warnings = prepare(paths).site.warnings
    assert [(w["what"], w["which"], w["source"]) for w in warnings] == [("config_changed", w, "c6") for w in which]
    assert all(isinstance(w["which"], str) and (w["now"] is None or isinstance(w["now"], str)) for w in warnings)
    if which == ["vehicle_calibration"]:
        assert warnings[0]["survey"] == "0" * 16
    else:
        assert warnings[0]["survey"] == "0" * 12 and len(warnings[0]["now"]) == 12 and warnings[1]["survey"] is None


@pytest.mark.parametrize("over, why", [
    ({"encoder_model": "team_spec_quantized"}, ["encoder_model"]),
    ({"site_record_sha256": "0" * 64}, ["site_record"]),
    ({"map_id": "f" * 64, **bound_blocks("f" * 64)}, ["map_id"]),  # a whole report of another map
    ({"start_pose": "here"}, ["start_pose"]),
    # real survey plan 2.6 (Codex plan round 9): S10-A bounds wider than the surveyed zone, or no zone at all
    ({"zone": [-1.0, 9.0, -3.0, 3.0]}, ["bounds_mismatch"]),
    ({"zone": None}, ["bounds_mismatch"]),
])
def test_a_report_that_does_not_bind_this_run_is_refused(tmp_path, over, why):
    """Plan 5 (C6): another lidar hash, an encoder model, a start 0.11 m off -- each its own reason."""
    paths, _ = make_site(tmp_path, report_over=over)
    assert refused(paths) == [f"precondition:site_bundle:{w}" for w in why]


def _moved_start(tmp_path, dx_m, dyaw_deg):
    paths, p = make_site(tmp_path)
    x, y, yaw = p["report"]["start_pose"]
    p["report"]["start_pose"] = [x + dx_m, y, yaw + math.radians(dyaw_deg)]
    rpath = p["folder"] / "site_survey_report.json"
    rpath.write_text(json.dumps(p["report"]))
    p["row"]["survey_report"]["sha256"] = sha(rpath)
    p["row"]["start_pose"] = list(p["report"]["start_pose"])  # registered from the report
    paths.registry.write_text(yaml.safe_dump({"bundles": [p["row"]]}))
    return paths


@pytest.mark.parametrize("dx_m, dyaw_deg", [(0.11, 0.0), (0.0, 5.5)])
def test_a_surveyed_start_off_the_taped_one_is_a_warning(tmp_path, monkeypatch, dx_m, dyaw_deg):
    """Warn-not-refuse plan 1.2 (C6): a start 0.11 m (or 5.5 deg) from S10-A's taped start at the rear axle opens the
    map with a ``start`` warning (relocalization and the mission's start check still judge the truck itself)."""
    from forklift_core.live import real_site as rs_

    calls, real = [], rs_.check_site
    monkeypatch.setattr(rs_, "check_site", lambda site, **kw: calls.append(kw) or real(site, **kw))
    paths = _moved_start(tmp_path, dx_m, dyaw_deg)
    prep = prepare(paths)
    [w] = prep.site.warnings
    assert w["what"] == "start" and w["source"] == "c6" and w["tol_m"] == pytest.approx(0.10)
    if dx_m:
        assert w["start_m"] == pytest.approx(dx_m, abs=1e-6) and w["start_rad"] == pytest.approx(0.0, abs=1e-9)
    else:  # turning about the base moves the rear axle too
        assert w["start_rad"] == pytest.approx(math.radians(dyaw_deg)) and w["tol_rad"] > 0
    before = list(prep.site.warnings)
    assert real(prep.site, **calls[-1]) == [] and prep.site.warnings == before  # a second call adds nothing


def test_a_start_within_the_tolerance_is_taken(tmp_path):
    assert prepare(_moved_start(tmp_path, 0.09, 4.0)).site is not None


@pytest.mark.parametrize("over, why", [
    ({"l4": None}, "report_unreadable:fix=rebuild"),  # left out: no verdict to read
    ({"erase": {"verdict": "not_run", "map_id": None}}, "erase_not_run:fix=rebuild"),
    ({"erase": None}, "report_unreadable:fix=rebuild"),
    ({"reasons": ["l4_inputs_mismatch", "no_scans"]}, "no_scans:fix=resurvey"),  # a resurvey before a rebuild
    ({"reasons": ["site_record_changed"]}, "site_record_changed:fix=restore_record"),
    ({"judgement": None}, "judgement_unsupported:fix=rebuild"),
])
def test_a_report_without_a_map_bound_to_its_checks_is_refused_with_the_fix(tmp_path, over, why):
    """Warn-not-refuse plan 1.1 / 2.6: the shared judgement refuses at ``resolve_site``, naming one reason and the way
    to fix it."""
    paths, _ = make_site(tmp_path, report_over=over)
    assert refused(paths) == [f"precondition:site_bundle:report_not_accepted:{why}"]


@pytest.mark.parametrize("block", ["l4", "site_check"])
def test_a_check_of_another_map_is_refused(tmp_path, block):
    paths, p = make_site(tmp_path)
    assert refused(_rewrite(paths, p, lambda r: r[block].update(map_id="9" * 64))) == [
        "precondition:site_bundle:report_not_accepted:check_map_mismatch:fix=rebuild"]


@pytest.mark.parametrize("over", [{}, {"l4": {"verdict": "unjudged", "map_id": None}}, {"erase": None},
                                  {"site_check": {"points": 3}}, {"ok": False}])
def test_an_older_report_is_taken_only_under_the_older_rule(tmp_path, over):
    """No ``judgement``: ok, L4 and the erase check passed, the three checks on this map -- or refused."""
    paths, p = make_site(tmp_path)

    def older(r):
        for k in ("judgement", "reasons", "fit"):
            r.pop(k)
        r.update(site_check={"points": 3, "map_id": p["map_id"]}, l4={"verdict": "pass", "map_id": p["map_id"]},
                 erase={"verdict": "pass", "map_id": p["map_id"]})
        r.update(over)
    _rewrite(paths, p, older)
    if not over:
        assert prepare(paths).site.warnings == []
    else:
        [why] = refused(paths)
        assert why.startswith("precondition:site_bundle:report_not_accepted:legacy:") and why.endswith(":fix=rebuild")


def test_quality_failures_open_the_map_with_survey_warnings(tmp_path):
    """Warn-not-refuse plan 1.1: L4 failed, the erase check failed, the fit past the start tolerance -- warnings."""
    paths, p = make_site(tmp_path)

    def failed(r):
        r["reasons"] = ["fit_not_ok", "l4_not_passed", "erase_not_passed"]
        r["fit"].update(ok=False, transform=[0.2, 0.0, 0.0])
        r["l4"].update(verdict="fail", reason="not_localized")
        r["erase"].update(verdict="fail", reasons=["person_suspected"])
    _rewrite(paths, p, failed)
    warnings = prepare(paths).site.warnings
    assert [w["what"] for w in warnings] == ["fit_not_ok", "l4_failed", "erase_not_passed"]
    assert all(w["source"] == "survey" for w in warnings)


def test_a_survey_only_warning_reaches_the_head_row_and_the_screen_line(tmp_path):
    """Combined with transport PR-a (#765): the run's head row keeps the warnings with their figures and the screen
    gets ``site_warning:<what>[:<which>]`` -- also when the only warning is the survey's."""
    paths, p = make_site(tmp_path)

    def l4_failed(r):
        r["reasons"] = ["l4_not_passed"]
        r["l4"].update(verdict="fail", reason="not_localized")
    _rewrite(paths, p, l4_failed)
    prep = prepare(paths)
    head = rr.header_row(prep, synthetic=False)
    assert head["site_warnings"] == [{"what": "l4_failed", "source": "survey", "reason": "not_localized",
                                      "stage": "run"}]
    assert rr.site_warning_lines(prep) == ["site_warning:l4_failed"]


def test_a_c6_settings_warning_names_its_file_on_the_screen_line(tmp_path):
    paths, _ = make_site(tmp_path, report_over={"config_sha256": {"lidar": "0" * 64, "chassis": None}})
    prep = prepare(paths)
    assert rr.site_warning_lines(prep) == ["site_warning:config_changed:lidar", "site_warning:config_changed:chassis"]
    assert [w["which"] for w in rr.header_row(prep, synthetic=False)["site_warnings"]] == ["lidar", "chassis"]


def test_the_rows_registry_warnings_come_before_c6s_own(tmp_path):
    """Plan 2.2: survey -> registry -> c6, one per (what, which); the registry's start stays."""
    paths, p = make_site(tmp_path)
    p["row"]["warnings"] = [{"what": "start", "source": "registry", "start_m": 0.2},
                            {"what": "l4_failed", "source": "survey"}]  # survey ones are recomputed, not read
    paths = _moved_start_row(paths, p, 0.11)
    warnings = prepare(paths).site.warnings
    assert [(w["what"], w["source"]) for w in warnings] == [("start", "registry")]


def _rewrite(paths, p, change):
    change(p["report"])
    rpath = p["folder"] / "site_survey_report.json"
    rpath.write_text(json.dumps(p["report"]))
    p["row"]["survey_report"]["sha256"] = sha(rpath)
    paths.registry.write_text(yaml.safe_dump({"bundles": [p["row"]]}))
    return paths


def _moved_start_row(paths, p, dx_m):
    def move(r):
        x, y, yaw = r["start_pose"]
        r["start_pose"] = [x + dx_m, y, yaw]
        p["row"]["start_pose"] = list(r["start_pose"])
    return _rewrite(paths, p, move)



def test_c6_runs_the_s10a_the_row_was_registered_with(tmp_path):
    """Real survey plan 2.7-2 (Codex C3 round 3 P2): the registration binds the S10-A bytes it checked into the row
    (``s10a_sha256``); C6 compares the bytes this run parsed -- an S10-A edited after registration, or a row without
    the hash (never written by the registration tool), is refused."""
    paths, p = make_site(tmp_path)
    d = yaml.safe_load(paths.s10a.read_text())
    d["max_speed_mps"] = 0.1  # a change the other checks do not see
    paths.s10a.write_text(yaml.safe_dump(d))
    assert refused(paths) == ["precondition:site_bundle:s10a_mismatch"]
    paths, p = make_site(tmp_path / "b")
    row = {k: v for k, v in p["row"].items() if k != "s10a_sha256"}
    paths.registry.write_text(yaml.safe_dump({"bundles": [row]}))
    assert refused(paths) == ["precondition:site_bundle:s10a_mismatch"]


def test_a_report_not_accepted_is_refused(tmp_path):
    paths, _ = make_site(tmp_path, report_over={"kind": "site_survey/0"})
    assert refused(paths) == ["precondition:site_bundle:report_not_accepted:report_kind:fix=rebuild"]
    paths, _ = make_site(tmp_path / "b", report_over={"ok": False})  # the report's flag is not trusted
    assert prepare(paths).site.warnings == []


def test_the_operating_lidar_file_is_parsed_from_the_bytes_hashed_at_the_start(tmp_path, monkeypatch):
    """Codex U2a round 2 P2-2: other bytes read for parsing than those hashed at the start refuse the run."""
    paths, _ = make_site(tmp_path)
    real_sha = rr._sha  # noqa: SLF001
    calls = {"lidar": 0}

    def fake(path):
        h = real_sha(path)
        if str(path) == str(paths.lidar_config):
            calls["lidar"] += 1
            return "0" * 64 if calls["lidar"] == 1 else h  # A at the start, B parsed, A at the end
        return h

    monkeypatch.setattr(rr, "_sha", fake)
    assert "files_changed_while_preparing:lidar" in refused(paths)


def test_the_hil_and_replay_runs_need_no_site():
    """The HIL run keeps its own map (S10-A's id or a bundle by hand): no registry is read."""
    assert rsite.PREFIX == "precondition:site_bundle"
    prep = rr.prepare_run(rr.RunPaths(s10a=REPO / "config/real/s10a_hil.yaml", registry=REPO / "nonexistent.yaml"),
                          clock=lambda: START, jobs_factory=InlineJobs)
    assert prep.site is None


def test_the_bridge_laser_tool_prints_the_hellos_value():
    import sys

    sys.path.insert(0, str(REPO / "tools"))
    import real_bridge_laser as tool

    from forklift_core.sensors.lidar_cfg import load_lidar_config

    urdf = chassis_model_path(REPO / "config/real/vehicle.yaml").parent / "forklift.urdf"
    want = rr.bridge_laser_xyz_yaw(load_lidar_config(REPO / "config/real/lidar.yaml"), rr.chassis_reference(urdf)[1])
    assert tool.laser_param(REPO / "config/real/lidar.yaml", REPO / "config/real/vehicle.yaml") == list(want)
    assert tool.main(["--lidar", str(REPO / "nonexistent.yaml")]) == 1


# --- Codex U2b round 1 ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("row_start", [None, "here", [0.0, 0.0], "moved"])
def test_the_rows_start_must_be_the_reports(tmp_path, row_start):
    """P2-1: the row's start (the hello's and relocalization's) is checked against the report's, not skipped."""
    paths, p = make_site(tmp_path)
    if row_start == "moved":
        row_start = [p["row"]["start_pose"][0] + 0.11, *p["row"]["start_pose"][1:]]
    p["row"]["start_pose"] = row_start
    paths.registry.write_text(yaml.safe_dump({"bundles": [p["row"]]}))
    assert refused(paths) == ["precondition:site_bundle:row_start"]


def test_the_chassis_urdf_is_parsed_from_the_bytes_hashed_at_the_start(tmp_path, monkeypatch):
    """P2-2: other URDF bytes than those hashed at the start refuse the run (A -> B -> A)."""
    paths, _ = make_site(tmp_path)
    urdf = chassis_model_path(paths.vehicle).parent / "forklift.urdf"
    real_sha = rr._sha  # noqa: SLF001
    calls = {"n": 0}

    def fake(path):
        h = real_sha(path)
        if Path(path) == urdf:
            calls["n"] += 1
            return "0" * 64 if calls["n"] == 1 else h
        return h

    monkeypatch.setattr(rr, "_sha", fake)
    assert "files_changed_while_preparing:chassis_urdf" in refused(paths)


def test_the_bundle_grid_is_the_one_its_hash_names(tmp_path, monkeypatch):
    """P2-3: the grid the planner takes is parsed from the bytes whose hash makes the map id (one read per file)."""
    from forklift_core.live import real_site as rs_

    paths, p = make_site(tmp_path)
    reads = []
    real_read = rs_._read  # noqa: SLF001

    def counting(path, what):
        reads.append(Path(path).name)
        return real_read(path, what)

    monkeypatch.setattr(rs_, "_read", counting)
    prep = prepare(paths)
    assert reads.count("grid.npz") == 1 and prep.map_id == p["map_id"]


def test_a_bundle_whose_files_differ_from_the_manifest_or_another_map(tmp_path):
    paths, p = make_site(tmp_path)
    (p["folder"] / "map.data").write_bytes(b"other")
    assert refused(paths) == ["precondition:site_bundle:bundle_files"]
    paths, p = make_site(tmp_path / "b")
    d = yaml.safe_load(paths.s10a.read_text())
    d["map_id"] = "e" * 64
    paths.s10a.write_text(yaml.safe_dump(d))
    assert refused(paths) == ["precondition:site_bundle:map_id"]  # the plan's reason, not the loader's


def test_a_folder_linked_out_of_the_root_is_refused(tmp_path):
    paths, p = make_site(tmp_path)
    outside = tmp_path / "outside"
    p["folder"].rename(outside)
    (p["root"] / p["folder"].name).symlink_to(outside, target_is_directory=True)
    assert refused(paths) == ["precondition:site_bundle:row_folder_outside_root"]


def test_a_missing_registry_tool_refuses_and_leaves_no_half_module(monkeypatch, tmp_path):
    import sys

    from forklift_core.live import real_site as rs_

    monkeypatch.setattr(rs_, "REPO", tmp_path)
    monkeypatch.delitem(sys.modules, "slam_bundle_registry", raising=False)
    for _ in range(2):
        with pytest.raises(rs_.SiteRefused) as err:
            rs_._registry_module()  # noqa: SLF001
        assert err.value.reason.startswith("precondition:site_bundle:registry_tool:")
        assert "slam_bundle_registry" not in sys.modules


# --- Codex U2b round 2 P3 ------------------------------------------------------------------------------------------------
def test_a_missing_registry_tool_is_its_own_reason_in_the_preparation(tmp_path, monkeypatch):
    import sys

    from forklift_core.live import real_site as rs_

    paths, _ = make_site(tmp_path)
    monkeypatch.setattr(rs_, "REPO", tmp_path / "nowhere")
    monkeypatch.delitem(sys.modules, "slam_bundle_registry", raising=False)
    [why] = refused(paths)
    assert why.startswith("precondition:site_bundle:registry_tool:")


def test_a_rotated_grid_origin_is_a_structured_refusal(tmp_path):
    paths, p = make_site(tmp_path)
    folder = p["folder"]
    np.savez(folder / "grid.npz", data=np.zeros((50, 70), np.int8), origin=np.asarray((-1.0, -2.5, 0.1)),
             resolution_m=0.1)
    hashes = {name: sm.file_sha256(folder / name) for name in sm.BUNDLE_FILES}
    map_id = sm.map_id_of(hashes)
    (folder / "manifest.json").write_text(json.dumps({"format": sm.FORMAT, "map_id": map_id, "files": hashes}))
    d = yaml.safe_load(paths.s10a.read_text())
    d["map_id"] = map_id
    paths.s10a.write_text(yaml.safe_dump(d))
    p["report"].update(map_id=map_id, **bound_blocks(map_id))
    p["row"]["map_id"] = map_id
    rpath = folder / "site_survey_report.json"
    rpath.write_text(json.dumps(p["report"]))
    p["row"]["survey_report"]["sha256"] = sha(rpath)
    p["row"]["s10a_sha256"] = sha(paths.s10a)
    paths.registry.write_text(yaml.safe_dump({"bundles": [p["row"]]}))
    [why] = refused(paths)
    assert why.startswith("precondition:site_bundle:bundle_grid:")


@pytest.mark.parametrize("name", ["layer", "budget", "s10a", "settings", "watch", "vehicle"])
def test_the_operating_files_are_parsed_from_the_bytes_hashed(tmp_path, monkeypatch, name):
    """Codex U3e-2 rounds 1-2: a file replaced and put back while preparing -- the hashes at both ends see A, the one
    read the run parses sees B -- refuses the run instead of leaving B's values in the prep (a check of the parse
    itself: the hash function is left alone)."""
    paths, _ = make_site(tmp_path)
    target = Path(getattr(paths, name)).resolve()
    real_read = Path.read_bytes
    seen = {"n": 0}

    def file_sha(path):  # the hashes at both ends: the file as it is (A)
        with open(path, "rb") as fh:
            return hashlib.sha256(fh.read()).hexdigest()

    def read_bytes(self):  # every read for parsing: B
        data = real_read(self)
        if Path(self).resolve() == target:
            seen["n"] += 1
            return data + b"\n# replaced while preparing\n"
        return data

    monkeypatch.setattr(rr, "_sha", file_sha)
    monkeypatch.setattr(Path, "read_bytes", read_bytes)
    reasons = refused(paths)
    # the S10-A parsed (B) is not the one the row was registered with (A): C6 refuses it before the end comparison
    # (plan 2.7-2) -- either refusal keeps B out of the prep
    want = {f"files_changed_while_preparing:{name}"} | ({"precondition:site_bundle:s10a_mismatch"} if name == "s10a"
                                                        else set())
    assert seen["n"] >= 1 and want & set(reasons), reasons


def test_a_budget_that_could_never_end_an_overdue_is_refused(tmp_path):
    """Codex U3e-2 P2-3: a .nan (or non-positive) overdue_end would hold layer_overdue for good."""
    import yaml

    import dataclasses

    paths, _ = make_site(tmp_path)
    b = yaml.safe_load(Path(paths.budget).read_text())
    b["overdue_end"]["seconds"] = float("nan")
    budget = tmp_path / "budget_nan.yaml"  # a copy: the repository's own file is never written
    budget.write_text(yaml.safe_dump(b))
    assert "precondition:C13:budget:overdue_end:invalid" in refused(dataclasses.replace(paths, budget=str(budget)))


def test_a_vehicle_file_given_through_a_link_finds_its_chassis_beside_the_target(tmp_path):
    """Codex U3e-2 round 4 P2-2: the chassis model a vehicle.yaml names is relative to the file it really is, on the
    operating path as in the loaders (a link elsewhere does not move it)."""
    import dataclasses

    paths, _ = make_site(tmp_path)
    links = tmp_path / "links"
    links.mkdir()
    link = links / "vehicle.yaml"
    link.symlink_to(Path(paths.vehicle).resolve())
    prep = prepare(dataclasses.replace(paths, vehicle=str(link)))
    assert prep is not None
