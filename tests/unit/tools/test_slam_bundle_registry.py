"""The survey map bundle registry (live-default plan S3 D1/D2): accepted bundles only, found by the scene file's content
and the odometry model, each with its full map id and its start pose as map <- base_link."""

import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

from tools import slam_bundle_registry as reg


def _manifest(scene_hash="s" * 64, model="team_spec_quantized", map_id="a" * 64):
    return {"map_id": map_id, "inputs": {"scene_file": {"path": "line_m_session.json", "sha256": scene_hash}},
            "run": {"arguments": {"layout": "scene", "encoder_model": model}}}


def _report(ok=True, world_ok=True, position=0.092, yaw=0.006, map_id="a" * 64):
    return {"ok": ok, "map_id": map_id, "world": {"ok": world_ok, "position_max_m": position, "yaw_max_rad": yaw}}


def test_the_start_pose_is_the_base_link_pose_whatever_its_heading():
    yaw = 2.5  # not 0: the quaternion's heading, not the rear axle's place
    row = np.array([1.0, -2.0, 0.1, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    x, y, h = reg.start_pose(row)
    assert (x, y) == (1.0, -2.0) and math.isclose(h, yaw)


def test_only_an_accepted_survey_enters_the_registry():
    e = reg.entry(_manifest(), _report(), folder="line_m_tsq_aaaaaaaaaaaa", start=[1.0, 2.0, 0.5], name="line_m")
    assert e["map_id"] == "a" * 64 and e["scene_sha256"] == "s" * 64 and e["encoder_model"] == "team_spec_quantized"
    assert e["start_pose"] == [1.0, 2.0, 0.5] and e["v2"] == {"position_max_m": 0.092, "yaw_max_rad": 0.006}
    for bad in (_report(ok=False), _report(world_ok=False)):
        with pytest.raises(ValueError, match="not accepted"):
            reg.entry(_manifest(), bad, folder="f", start=[0, 0, 0], name="line_m")
    with pytest.raises(ValueError, match="scene file"):
        reg.entry({**_manifest(), "inputs": {}}, _report(), folder="f", start=[0, 0, 0], name="factory")


def test_lookup_by_scene_content_and_odometry_model():
    a = reg.entry(_manifest(), _report(), folder="fa", start=[0, 0, 0], name="line_m")
    b = reg.entry(_manifest(scene_hash="t" * 64, map_id="b" * 64), _report(map_id="b" * 64), folder="fb", start=[0, 0, 0],
                  name="random_m")
    book = reg.put(reg.put({"bundles": []}, a), b)
    assert reg.lookup(book, "s" * 64, "team_spec_quantized")["folder"] == "fa"
    assert reg.lookup(book, "t" * 64, "team_spec_quantized")["folder"] == "fb"
    assert reg.lookup(book, "s" * 64, "reported") is None  # a bundle is bound to its odometry model
    assert reg.lookup(book, "u" * 64, "team_spec_quantized") is None
    # a new accepted survey of the same scene and model replaces the old row
    a2 = reg.entry(_manifest(map_id="c" * 64), _report(position=0.05, map_id="c" * 64), folder="fa2", start=[0, 0, 0], name="line_m")
    book = reg.put(book, a2)
    assert len(book["bundles"]) == 2 and reg.lookup(book, "s" * 64, "team_spec_quantized")["map_id"] == "c" * 64


def test_the_lookup_command_prints_what_the_launcher_reads(tmp_path, capsys):
    scene = tmp_path / "line_m_session.json"
    scene.write_text(json.dumps({"name": "line_m"}))
    row = reg.entry(_manifest(scene_hash=reg.sha256(scene)), _report(), folder="fa", start=[1.0, -2.0, 2.5],
                    name="line_m")
    book = tmp_path / "bundles.yaml"
    reg.write(book, reg.put({"bundles": []}, row))
    assert reg.main(["lookup", str(book), "--scene-file", str(scene), "--encoder-model", "team_spec_quantized"]) == 0
    assert capsys.readouterr().out.split() == ["fa", "a" * 64, "1.0,-2.0,2.5", "no"]
    assert reg.main(["lookup", str(book), "--scene-file", str(scene), "--encoder-model", "reported"]) == reg.NONE


def test_a_missing_registry_is_an_error_not_an_empty_one(tmp_path):
    # Codex implementation review P2: a lookup on a registry file that is not there read as "no row" -> mapping
    scene = tmp_path / "s.json"
    scene.write_text("{}")
    with pytest.raises(FileNotFoundError):
        reg.main(["lookup", str(tmp_path / "absent.yaml"), "--scene-file", str(scene), "--encoder-model", "reported"])
    assert reg.read(tmp_path / "absent.yaml", missing_ok=True) == {"bundles": []}  # what add starts from


def test_the_report_must_be_the_bundles_own():
    # Codex P2: an accepted report of survey A with the manifest of bundle B registered B
    with pytest.raises(ValueError, match="map_id"):
        reg.entry(_manifest(map_id="b" * 64), {**_report(), "map_id": "a" * 64}, folder="f", start=[0, 0, 0],
                  name="line_m")
    assert reg.entry(_manifest(), {**_report(), "map_id": "a" * 64}, folder="f", start=[0, 0, 0], name="line_m")
    with pytest.raises(ValueError, match="map_id"):  # round 2: a report without its id is not the bundle's either
        reg.entry(_manifest(), {**_report(), "map_id": None}, folder="f", start=[0, 0, 0], name="line_m")


def test_the_survey_run_and_nodes_must_be_the_reports_own(tmp_path):
    s, t = tmp_path / "s", tmp_path / "t"
    report = {**_report(), "map_id": "a" * 64, "epoch": str(s / "epoch_1"), "readback": str(s / "readback")}
    reg.check_sources(report, s / "epoch_1" / "run", s / "readback" / "dump" / "nodes.csv")
    with pytest.raises(ValueError, match="survey run"):
        reg.check_sources(report, t / "epoch_1" / "run", s / "readback" / "dump" / "nodes.csv")
    with pytest.raises(ValueError, match="nodes"):
        reg.check_sources(report, s / "epoch_1" / "run", t / "readback" / "dump" / "nodes.csv")


# --- "relocalizable at its start" (lead 2026-10-31, start relocalization plan 7.1 (a)) ---
def test_a_new_row_is_not_marked_relocalizable_at_its_start():
    e = reg.entry(_manifest(), _report(), folder="f", start=[0, 0, 0], name="line_m")
    assert e["start_relocalizable"] is False and e["start_reloc_evidence"] is None
    assert reg.start_relocalizable(e) is False
    # a new survey of the same scene and model replaces the row, its mark with it (the evidence was the old map's)
    book = reg.mark(reg.put({"bundles": []}, e), "line_m", True, "ws1 job 1, 2026-10-31: competitor, truth first")
    book = reg.put(book, reg.entry(_manifest(map_id="c" * 64), _report(map_id="c" * 64), folder="g", start=[0, 0, 0],
                                   name="line_m"))
    assert reg.start_relocalizable(reg.lookup(book, "s" * 64, "team_spec_quantized")) is False


def test_marking_a_row_needs_its_evidence_and_its_name():
    book = reg.put({"bundles": []}, reg.entry(_manifest(), _report(), folder="f", start=[0, 0, 0], name="line_m"))
    marked = reg.mark(book, "line_m", True, "ws1 job 13426, 2026-10-31")
    row = reg.lookup(marked, "s" * 64, "team_spec_quantized")
    assert reg.start_relocalizable(row) is True and row["start_reloc_evidence"] == "ws1 job 13426, 2026-10-31"
    assert reg.start_relocalizable(reg.lookup(book, "s" * 64, "team_spec_quantized")) is False  # a copy, not in place
    for evidence in (None, "", "  "):
        with pytest.raises(ValueError, match="evidence"):
            reg.mark(book, "line_m", True, evidence)
    unmarked = reg.mark(marked, "line_m", False, "ws1 job 13426: uninformative x3")
    assert reg.start_relocalizable(reg.lookup(unmarked, "s" * 64, "team_spec_quantized")) is False
    with pytest.raises(ValueError, match="no registry row"):
        reg.mark(book, "random_m", True, "x")


def test_a_mark_that_is_not_a_yes_or_no_does_not_read():
    row = reg.entry(_manifest(), _report(), folder="f", start=[0, 0, 0], name="line_m")
    for bad in ("yes", 1, None):
        with pytest.raises(ValueError, match="start_relocalizable"):
            reg.start_relocalizable({**row, "start_relocalizable": bad})
    with pytest.raises(ValueError, match="evidence"):  # a yes without its evidence (edited by hand)
        reg.start_relocalizable({**row, "start_relocalizable": True})
    legacy = {k: v for k, v in row.items() if k not in ("start_relocalizable", "start_reloc_evidence")}
    assert reg.start_relocalizable(legacy) is False  # a row written before the mark: no


def test_the_lookup_command_says_whether_the_start_relocalizes(tmp_path, capsys):
    scene = tmp_path / "line_m_session.json"
    scene.write_text("{}")
    row = reg.entry(_manifest(scene_hash=reg.sha256(scene)), _report(), folder="fa", start=[1.0, -2.0, 2.5],
                    name="line_m")
    book = tmp_path / "bundles.yaml"
    reg.write(book, reg.put({"bundles": []}, row))
    look = ["lookup", str(book), "--scene-file", str(scene), "--encoder-model", "team_spec_quantized"]
    assert reg.main(look) == 0 and capsys.readouterr().out.split()[3] == "no"
    assert reg.main(["mark", str(book), "--name", "line_m", "--relocalizable", "yes", "--evidence", "job 1"]) == 0
    capsys.readouterr()
    assert reg.main(look) == 0 and capsys.readouterr().out.split() == ["fa", "a" * 64, "1.0,-2.0,2.5", "yes"]


def test_every_registered_row_says_whether_it_relocalizes_at_its_start_and_why():
    from pathlib import Path

    book = reg.read(Path(reg.__file__).resolve().parents[1] / "config" / "slam_map_bundles.yaml")
    marks = {}
    for row in book["bundles"]:
        if reg.is_site(row):  # a real site row: no until its bench says otherwise (design 6.1 item 5)
            assert isinstance(row.get("start_relocalizable"), bool)
            continue
        assert isinstance(row.get("start_relocalizable"), bool) and str(row.get("start_reloc_evidence") or "").strip()
        marks[row["name"]] = reg.start_relocalizable(row)
    # the Isaac smoke of 2026-10-31 (ws1 13426): random_m's start found with its twins (an operator's pick), line_m's
    # start too bare to search (uninformative x3)
    assert marks == {"line_m": False, "random_m": True}


# --- real-site rows (design 2026-11-25-real-sources-pr7 6.1 item 5, PR 7c-2a; real survey plan 2.6) ---

H = "f" * 64
ZONE = [-1.0, 6.0, -2.5, 2.5]


FIT = "e" * 64


def _blocks(m):
    """A judgement-2 report's checks, all passed on ``m`` and bound to the report's fit."""
    return {"judgement": 2, "reasons": [],
            "fit": {"sha256": FIT, "ok": True, "transform": [0.0, 0.0, 0.0], "origin_rear": [0.0, 0.0, 0.0],
                    "limits": {"position_m": 0.10, "yaw_rad": 0.0873}},
            "site_check": {"points": 3, "position_max_m": 0.05, "yaw_max_rad": 0.02,
                           "limits": {"position_m": 0.10, "yaw_rad": 0.05}, "map_id": m, "fit_sha256": FIT,
                           "problems": [], "loo": {"ok": True, "position_max_m": 0.05, "yaw_max_rad": 0.02},
                           "direct": {"ok": True, "position_max_m": 0.03, "yaw_max_rad": 0.01},
                           "start": {"ok": True, "position_m": 0.0, "yaw_rad": 0.0,
                                     "limits": {"position_m": 0.10, "yaw_rad": 0.0873}}},
            "l4": {"verdict": "pass", "stage": "run", "reason": None, "map_id": m},
            "erase": {"verdict": "pass", "reasons": [], "map_id": m, "fixed_objects_sha256": "5" * 64,
                      "evidence": {"mask_sha256": "6" * 64, "final_map_id": m, "inputs": {"grid.npz": "7" * 64},
                                   "two_percent": {"kind": "first_fit", "map_id": "8" * 64}, "alignment": None,
                                   "supplement": None}}}


def _site_report(**kw):
    m = kw.get("map_id", "a" * 64)  # the three checks read the report's own map unless a test says otherwise
    base = {"kind": "site_survey/1", "ok": True, "site": "hall", "site_record_sha256": "1" * 64, "map_id": "a" * 64,
            "encoder_model": "team_spec_quantized", "start_pose": [0.33, 0.0, 0.0],
            "config_sha256": {"lidar": "2" * 64, "chassis": "3" * 64}, "zone": list(ZONE),
            "fixed_objects_sha256": "5" * 64,
            "raw": [{"path": "survey.jsonl", "sha256": "4" * 64}], **_blocks(m)}
    out = {**base, **kw}
    if isinstance(out.get("erase"), dict) and isinstance(out.get("fixed_objects_sha256"), str):
        out["erase"] = {**out["erase"], "fixed_objects_sha256": out["fixed_objects_sha256"]}  # judged on these objects
    return out


def _site(report=None, manifest=None, **kw):
    args = dict(name="hall_tsq", folder="hall_tsq_aaaaaaaaaaaa", report_name="site_report.json", report_sha256=H,
                site_record_sha256="1" * 64, s10a_map_id="a" * 64, s10a_start_rear=(0.0, 0.0, 0.0), rear_offset_m=0.34,
                tol_m=0.10, tol_rad=math.radians(5.0), s10a_bounds=tuple(ZONE), site_zone=tuple(ZONE),
                fixed_objects_sha256="5" * 64)
    return reg.site_entry(manifest or {"map_id": "a" * 64}, report or _site_report(), **{**args, **kw})


def test_a_site_row_binds_its_record_report_bundle_and_start():
    row = _site()
    assert reg.is_site(row) and "scene_sha256" not in row
    assert row["site_record_sha256"] == "1" * 64 and row["survey_report"] == {"path": "site_report.json", "sha256": H}
    assert row["map_id"] == "a" * 64 and row["start_pose"] == [0.33, 0.0, 0.0] and row["zone"] == ZONE
    assert row["v2"] == {"position_max_m": 0.05, "yaw_max_rad": 0.02} and row["start_relocalizable"] is False
    assert row["site_check_limits"] == {"position_m": 0.10, "yaw_rad": 0.05} and row["warnings"] == []


@pytest.mark.parametrize("change, what", [
    (dict(s10a_start_rear=(0.12, 0.0, 0.0)), "start"),          # start_rear disagrees (0.13 m)
    (dict(s10a_start_rear=(0.0, 0.0, 0.1)), "start"),           # 5.7 deg
    # Codex 7c-2a round 1: 9.9 cm / 4.9 deg at base_link is 12.8 cm at the rear axle the loop compares
    (dict(report=_site_report(start_pose=[0.34, -0.099, math.radians(4.9)])), "start"),
])
def test_a_start_off_the_tape_is_a_registry_warning(change, what):
    """Warn-not-refuse plan 2.4: the row is written; relocalization and the mission's start check judge the truck."""
    row = _site(**change)
    [w] = row["warnings"]
    assert w["what"] == what and w["source"] == "registry" and w["tol_m"] == pytest.approx(0.10)
    assert w["start_m"] > 0.10 or w["start_rad"] > math.radians(5.0)


def test_quality_failures_and_figures_over_the_limits_are_row_warnings():
    rep = _site_report(reasons=["l4_not_passed", "erase_not_passed"])
    rep["l4"] = {**rep["l4"], "verdict": "fail", "reason": "not_localized"}
    rep["erase"] = {**rep["erase"], "verdict": "fail", "reasons": ["zone_wall_lost"]}
    rep["site_check"] = {**rep["site_check"], "position_max_m": 0.12,
                         "loo": {**rep["site_check"]["loo"], "position_max_m": 0.12}}  # over the limit, ok as written
    row = _site(report=rep)
    assert [(w["what"], w["source"]) for w in row["warnings"]] == [
        ("site_check_not_ok", "survey"), ("l4_failed", "survey"), ("erase_not_passed", "survey")]
    assert row["v2"]["position_max_m"] == pytest.approx(0.12)  # the observed figures, over the limit as they are


@pytest.mark.parametrize("change, why", [
    (dict(site_record_sha256="9" * 64), "not the report's"),            # A's report, another site record
    (dict(s10a_map_id="b" * 64), "S10-A settings name map"),            # the S10-A file of another map
    (dict(manifest={"map_id": "b" * 64}), "not the bundle's"),          # A's report, B's bundle
    (dict(report=_site_report(encoder_model=7)), "encoder model"),
    (dict(report=_site_report(encoder_model="  ")), "encoder model"),
    (dict(report=_site_report(reasons=["no_scans"])), "report_not_accepted:no_scans:fix=resurvey"),
    (dict(report=_site_report(reasons=["site_record_changed"])), "report_not_accepted:site_record_changed:fix=restore_record"),
    (dict(report=_site_report(kind="survey")), "site_survey/1"),
    (dict(report=_site_report(site_check={**_blocks("a" * 64)["site_check"], "points": 2})), "marks"),
    (dict(report=_site_report(site_check={k: v for k, v in _blocks("a" * 64)["site_check"].items() if k != "limits"})),
     "report_not_accepted:report_unreadable"),  # the shared judgement reads the limits first
    (dict(report=_site_report(raw=[])), "survey records"),
    (dict(report=_site_report(config_sha256={"lidar": "2" * 64})), "settings hashes"),
    (dict(report=_site_report(start_pose=[0.3, float("nan"), 0.0])), "three finite"),
    (dict(manifest={"map_id": "a" * 64, "run": {"arguments": {"encoder_model": "reported"}}}), "encoder model"),
    # real survey plan 2.6 (Codex plan round 9): S10-A bounds wider than the surveyed zone; the zone not the site
    # record's; the fixed objects edited after the build judged people against them
    (dict(s10a_bounds=(-1.0, 9.0, -2.5, 2.5)), "bounds_mismatch"),
    (dict(site_zone=(-1.0, 9.0, -2.5, 2.5)), "not the site record's"),
    (dict(report=_site_report(zone=None)), "not the site record's"),
    (dict(fixed_objects_sha256="6" * 64), "fixed objects"),
    (dict(report=_site_report(fixed_objects_sha256=None)), "check_layout_mismatch"),  # the erase judged other objects
])
def test_a_site_row_is_refused_when_its_parts_disagree(change, why):
    with pytest.raises(ValueError, match=why):
        _site(**change)


# warn-not-refuse plan 1.1: add-site and C6 share one judgement -- a check not bound to this map or not run refuses,
# and an older report (no judgement) is taken only under the older rule (L4 and erase passed on this very map)
@pytest.mark.parametrize("over, why", [
    ({"l4": None}, "report_unreadable"),
    ({"l4": {"verdict": True, "stage": "run", "map_id": "a" * 64}}, "report_unreadable"),
    ({"erase": {"verdict": "not_run", "map_id": None}}, "erase_not_run"),
    ({"erase": "pass"}, "report_unreadable"),
    ({"l4": {"verdict": "pass", "stage": "run", "map_id": "b" * 64}}, "check_map_mismatch"),
    ({"site_check": {**_blocks("b" * 64)["site_check"]}}, "check_map_mismatch"),
    ({"site_check": {**_blocks("a" * 64)["site_check"], "fit_sha256": "0" * 64}}, "site_check_unbound"),
])
def test_a_site_row_needs_its_checks_bound_to_this_map(over, why):
    report = {k: v for k, v in _site_report(**over).items() if v is not None}
    with pytest.raises(ValueError, match=f"report_not_accepted:.*{why}"):
        _site(report=report)


@pytest.mark.parametrize("over", [{}, {"l4": {"verdict": "unjudged", "map_id": "a" * 64}},
                                  {"erase": {"verdict": "pass", "map_id": "b" * 64}}, {"ok": False}])
def test_an_older_report_is_taken_only_under_the_older_rule(over):
    older = {k: v for k, v in _site_report().items() if k not in ("judgement", "reasons", "fit")}
    older.update(l4={"verdict": "pass", "map_id": "a" * 64}, erase={"verdict": "pass", "map_id": "a" * 64},
                 site_check={**_CHECK, "map_id": "a" * 64})
    older.update(over)
    if not over:
        assert _site(report=older)["warnings"] == []
    else:
        with pytest.raises(ValueError, match="report_not_accepted:legacy:"):
            _site(report=older)


_CHECK = {"points": 3, "position_max_m": 0.05, "yaw_max_rad": 0.02, "limits": {"position_m": 0.10, "yaw_rad": 0.05}}


def test_three_marks_are_the_site_check():
    assert reg.SITE_CHECK_POINTS == 3  # lead 2026-12-03 (plan 2.6): three marks, not the design's five


def test_a_mixed_registry_keeps_both_kinds_apart():
    scene = reg.entry(_manifest(), _report(), folder="fa", start=[0, 0, 0], name="line_m")
    site = _site()
    book = reg.put(reg.put({"bundles": []}, scene), site)
    assert reg.lookup(book, "s" * 64, "team_spec_quantized")["folder"] == "fa"
    assert reg.lookup_site(book, "1" * 64, "team_spec_quantized")["folder"] == "hall_tsq_aaaaaaaaaaaa"
    assert reg.lookup_site(book, "s" * 64, "team_spec_quantized") is None  # a scene hash never finds a site row
    assert reg.lookup(book, "1" * 64, "team_spec_quantized") is None
    assert reg.lookup_site(book, "1" * 64, "reported") is None
    # a new survey of the same site record and model replaces only the site row
    book = reg.put(book, _site(folder="hall_tsq_bbbbbbbbbbbb"))
    assert len(book["bundles"]) == 2
    assert reg.lookup_site(book, "1" * 64, "team_spec_quantized")["folder"] == "hall_tsq_bbbbbbbbbbbb"
    # marking works by name on either kind
    book = reg.mark(book, "hall_tsq", True, "bench 7, 2026-12-01")
    assert reg.start_relocalizable(reg.lookup_site(book, "1" * 64, "team_spec_quantized"))


def _bundle(root, name, data=b"data"):
    """A real bundle folder (load_bundle reads it) under the bundle root."""
    from forklift_core.localization import slam_map as sm

    folder = root / name
    folder.mkdir(parents=True)
    (folder / "map.posegraph").write_bytes(b"graph")
    (folder / "map.data").write_bytes(data)
    np.savez(folder / "grid.npz", data=np.zeros((10, 10), np.int8), origin=np.asarray((0.0, 0.0, 0.0)),
             resolution_m=0.1)
    hashes = {n: sm.file_sha256(folder / n) for n in sm.BUNDLE_FILES}
    (folder / "manifest.json").write_text(json.dumps({"format": sm.FORMAT, "map_id": sm.map_id_of(hashes),
                                                      "files": hashes}))
    return folder, sm.map_id_of(hashes)


REPO = Path(reg.__file__).resolve().parents[1]
LIDAR_TEST = REPO / "tests/fixtures/replay/lidar_test.yaml"  # TEST ONLY: its bound applies to make_record's frames


@pytest.fixture(scope="module")
def adapter_frames(tmp_path_factory):
    """TEST ONLY: v2 adapter frames (make_record's, not marked synthetic) with their receipt times."""
    sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
    import make_record as mr

    path = tmp_path_factory.mktemp("rec") / "obs.jsonl"
    mr.write_record(path, seconds=3.0, imu=False, synthetic=False)
    return [(int(r["host_recv_ns"]), r["frame"]) for r in map(json.loads, path.read_text().splitlines())
            if r.get("t") == "scan"]


def _survey_rows(head, frames, *, marks=3, supplement=False):
    start, end = frames[0][0] - 1_000_000, frames[-1][0] + 1_000_000  # the window around the scans
    rows = [head, {"t": "survey_start", "host_ns": start}]
    for i, (ns, frame) in enumerate(frames):
        rows.append({"t": "state", "host_ns": ns, "conn": 1, "delay_bound_s": 0.004})
        rows.append({"t": "survey_scan", "host_recv_ns": ns, "frame": frame})
        if not supplement and i < marks:
            rows.append({"t": "survey_mark", "index": i + 1, "host_ns": ns})
    rows += [{"t": "survey_end", "host_ns": end}, {"t": "footer", "ended": True, "end_ns": end, "scans": len(frames),
                                                 "marks": 0 if supplement else marks, "after_end_states": 1,
                                                 "measured_after_end": True, "dropped": 0, "write_errors": 0}]
    return rows


def _write_survey(path, rows):
    from forklift_core.live import survey_record as sv

    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    sv._write_ok(path)  # noqa: SLF001 -- as the recorder does after a clean close


def _survey_head(p, **over):
    head = {"t": "header", "schema": "teleop_bridge_record/1", "tool": "teleop_bridge.py",
            "device": "/dev/forklift-mcu", "synthetic": None, "host_boot_id": "boot-1",
            "config": {"vehicle": {"calibration_id": p["cal"]}},
            "lidar": {"path": "lidar_test.yaml", "sha256": reg.sha256(p["lidar"])},
            "chassis_urdf": {"path": "forklift.urdf", "sha256": reg.sha256(p["urdf"])},
            "survey": {"name": "hall", "drive": 1, "site_record_sha256": reg.sha256(p["record"]), "scan_socket": "x"}}
    return {**head, **over}


def _report_for(p, raw_names):
    """The report's raw list and scan source for these files of the survey folder (as the build writes them)."""
    from forklift_core.live.survey_scans import scan_summary
    from forklift_core.sensors.lidar_cfg import load_lidar_config

    kinds = {"survey.jsonl": "survey", "survey_sup1.jsonl": "survey_sup"}
    raw = [{"kind": kinds.get(n, "ok"), "path": n, "sha256": reg.sha256(p["survey"] / n)} for n in raw_names]
    recs = [p["survey"] / n for n in raw_names if not n.endswith(".ok")]
    return {**p["body"], "raw": raw, "scan_source": scan_summary(recs, load_lidar_config(p["lidar"]))}


def _site_setup(tmp_path, frames):
    """A bundle root with one bundle and a survey folder (the survey record, its .ok and the report), the S10-A file
    naming the bundle's map and the site record's zone, the site record and layout; returns the add-site argv."""
    import yaml

    from forklift_core.live import site_record as sr
    from forklift_core.live.real_autonomy import load_s10a
    from forklift_core.live.real_run import chassis_reference
    from forklift_core.localization.start_reloc import base_from_rear
    from forklift_core.plant.real_vehicle import chassis_model_path, load_real_vehicle

    vehicle = REPO / "config/real/vehicle.yaml"
    urdf = chassis_model_path(vehicle).parent / "forklift.urdf"
    root = tmp_path / "bundles"
    bundle, map_id = _bundle(root, "hall_s1b1")
    record = tmp_path / "site_record.yaml"
    record.write_text((REPO / "config/real/site/example_site_record.yaml").read_text())
    layout = tmp_path / "site_layout.yaml"
    layout.write_text((REPO / "config/real/site/example_site_layout.yaml").read_text())
    zone = list(sr.load_site_record(record).zone)
    s10a = yaml.safe_load((REPO / "config/real/s10a.yaml").read_text())
    s10a.update(map_id=map_id, bounds=zone)
    s10a_path = tmp_path / "s10a.yaml"
    s10a_path.write_text(yaml.safe_dump(s10a))
    _tip, rear_offset, _c = chassis_reference(urdf)
    start = base_from_rear(tuple(float(v) for v in load_s10a(s10a_path).start_rear), rear_offset)
    survey = root / "hall_s1"
    survey.mkdir()
    cal = load_real_vehicle(vehicle).calibration_id
    p = {"urdf": urdf, "record": record, "layout": layout, "survey": survey, "root": root, "bundle": bundle,
         "map_id": map_id,
         "start": start, "cal": cal, "lidar": LIDAR_TEST, "frames": frames, "s10a": s10a_path}
    _write_survey(survey / "survey.jsonl", _survey_rows(_survey_head(p), frames))
    p["body"] = _site_report(site_record_sha256=reg.sha256(record), start_pose=list(start), map_id=map_id,
                             config_sha256={"lidar": reg.sha256(LIDAR_TEST), "chassis": reg.sha256(urdf)},
                             vehicle_calibration_id=cal, zone=zone,
                             fixed_objects_sha256=sr.fixed_objects_sha256(sr.load_site_layout(layout)))
    report = survey / "site_survey_b1.json"
    p["report"] = report
    p["body"] = _report_for(p, ["survey.jsonl", "survey.jsonl.ok"])
    report.write_text(json.dumps(p["body"]))
    book = tmp_path / "bundles.yaml"
    p["book"] = book
    argv = ["add-site", str(book), "--name", "hall_tsq", "--bundle", str(bundle), "--report", str(report),
            "--site-record", str(record), "--site-layout", str(layout), "--s10a", str(s10a_path),
            "--vehicle", str(vehicle), "--lidar", str(LIDAR_TEST)]
    return argv, p


def test_the_add_site_command_hashes_the_record_itself(tmp_path, capsys, adapter_frames):
    """The registration reads the site record and hashes it; the S10-A start is compared at the rear axle; the row
    keeps the report's path relative to the bundle root."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    assert reg.main(argv) == 0
    capsys.readouterr()
    row = reg.read(p["book"])["bundles"][0]
    assert row["survey_report"] == {"path": "hall_s1/site_survey_b1.json", "sha256": reg.sha256(p["report"])}
    assert p["body"]["scan_source"]["accepted"] > 0 and p["body"]["scan_source"]["frame_bound"].get("ok", 0) > 0
    look = ["lookup-site", str(p["book"]), "--site-record", str(p["record"]), "--encoder-model", "team_spec_quantized"]
    assert reg.main(look) == 0
    folder, map_id, pose, yes = capsys.readouterr().out.split()
    assert folder == "hall_s1b1" and map_id == p["map_id"] and yes == "no"
    assert [float(v) for v in pose.split(",")] == pytest.approx(list(p["start"]))
    # an edited site record no longer matches the report (nor the survey record's header)
    p["record"].write_text(p["record"].read_text() + "# edited\n")
    with pytest.raises(ValueError, match="another site record|not the report's"):
        reg.main(argv)
    assert reg.main(look) == 3


def test_a_survey_with_its_supplement_is_taken(tmp_path, adapter_frames):
    argv, p = _site_setup(tmp_path, adapter_frames[:12])
    head = _survey_head(p, survey={**_survey_head(p)["survey"], "supplement": 1})
    _write_survey(p["survey"] / "survey_sup1.jsonl", _survey_rows(head, adapter_frames[12:], supplement=True))
    names = ["survey.jsonl", "survey.jsonl.ok", "survey_sup1.jsonl", "survey_sup1.jsonl.ok"]
    p["report"].write_text(json.dumps(_report_for(p, names)))
    assert reg.main(argv) == 0


def test_a_left_over_manifest_does_not_carry_another_bundles_files_in(tmp_path, adapter_frames):
    """Codex 7c-2a round 1: A's manifest with B's map file in the folder is refused (load_bundle)."""
    from forklift_core.localization.slam_map import MapBundleError

    argv, p = _site_setup(tmp_path, adapter_frames)
    (p["bundle"] / "map.data").write_bytes(b"B's data")
    with pytest.raises(MapBundleError, match="differ from the manifest"):
        reg.main(argv)


def _rewrite(p, rows, name="survey.jsonl", raw=("survey.jsonl", "survey.jsonl.ok")):
    _write_survey(p["survey"] / name, rows)
    p["report"].write_text(json.dumps(_report_for(p, list(raw))))


@pytest.mark.parametrize("change, why", [
    (lambda p: (p["survey"] / "survey.jsonl").write_text("edited\n"), "by its content"),
    (lambda p: (p["survey"] / "survey.jsonl.ok").unlink(), "is not there"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "raw": p["body"]["raw"][:1]})), "its own .ok"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "raw": p["body"]["raw"][1:]})), "one survey record"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "raw": [{**r, "kind": "video"} if r["kind"] == "survey"
                                                                       else r for r in p["body"]["raw"]]})), "by its content"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "vehicle_calibration_id": "0" * 16})), "calibration"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "raw": [{"kind": "ok", "path": "../../s10a.yaml",
                                                                       "sha256": "0" * 64}]})), "not a plain path"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "config_sha256": {**p["body"]["config_sha256"],
                                                                                "chassis": "0" * 64}})), "chassis"),
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "raw": [{**r, "sha256": "0" * 64} if r["kind"] == "survey"
                                                                       else r for r in p["body"]["raw"]]})),
     "differs from the report's hash"),
    # the scans: the report's word is not taken (Codex plan round 2 P2)
    (lambda p: p["report"].write_text(json.dumps({**p["body"], "scan_source": {**p["body"]["scan_source"],
                                                                              "accepted": 999}})), "scan_source"),
])
def test_the_report_must_bind_one_survey_on_disk(tmp_path, adapter_frames, change, why):
    argv, p = _site_setup(tmp_path, adapter_frames)
    change(p)
    with pytest.raises(ValueError, match=why):
        reg.main(argv)


@pytest.mark.parametrize("change, why", [
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p, config={"vehicle": {"calibration_id": "0" * 16}}),
                                        p["frames"])), "another vehicle calibration"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p, lidar={"sha256": "0" * 64}), p["frames"])),
     "another lidar file"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p, survey={"name": "hall", "site_record_sha256": "0" * 64}),
                                        p["frames"])), "another site record"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p, device="/dev/pts/7"), p["frames"])), "rehearsal"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p, synthetic={"bench": {}}), p["frames"])), "rehearsal"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p), p["frames"], marks=2)), "marks"),
    (lambda p: _rewrite(p, [r for r in _survey_rows(_survey_head(p), p["frames"]) if r["t"] != "survey_end"]),
     "did not end cleanly"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p), p["frames"])[:-1]), "did not end cleanly"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p), p["frames"])[:-1]
                        + [{**_survey_rows(_survey_head(p), p["frames"])[-1], "dropped": 2}]), "did not end cleanly"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p), p["frames"])[:2] + [{"t": "refused", "why": "x"}]
                        + _survey_rows(_survey_head(p), p["frames"])[2:]), "was refused"),
    (lambda p: _rewrite(p, [r for r in _survey_rows(_survey_head(p), p["frames"]) if r["t"] != "survey_scan"]),
     "no scan the feed accepts"),
    (lambda p: _rewrite(p, _survey_rows(_survey_head(p), [(ns, "!!") for ns, _ in p["frames"]])),
     "no scan the feed accepts"),
])
def test_the_survey_record_is_a_whole_real_survey_drive(tmp_path, adapter_frames, change, why):
    argv, p = _site_setup(tmp_path, adapter_frames)
    change(p)
    with pytest.raises(ValueError, match=why):
        reg.main(argv)


NO_MARKS = {"ok": False, "points": 0, "marks": {}, "why": "no_marks", "limits": {"position_m": 0.10, "yaw_rad": 0.0524}}


def _unmarked(p, marks):
    """The survey as driven with ``marks`` marks and the report the build writes of it: none of them used."""
    p["body"]["site_check"].update(points=0, position_max_m=None, yaw_max_rad=None, ok=False, loo=dict(NO_MARKS),
                                   direct=dict(NO_MARKS))
    p["body"].update(ok=False, reasons=["fit_not_ok", "site_check_not_ok"])
    p["body"]["fit"].update(ok=False, transform=[0.0, 0.0, 0.0])
    _rewrite(p, _survey_rows(_survey_head(p), p["frames"], marks=marks))


@pytest.mark.parametrize("marks", [0, 2])
def test_a_survey_without_its_marks_is_registered_with_a_warning(tmp_path, adapter_frames, marks):
    """Lead 2026-12-24: the day's map was driven on without marks, and the registry refused it."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    _unmarked(p, marks)
    assert reg.main(argv) == 0
    (row,) = reg.read(p["book"])["bundles"]
    assert [w["what"] for w in row["warnings"]] == ["marks_missing"]
    assert row["v2"] == {"position_max_m": None, "yaw_max_rad": None}


def test_the_refusal_of_a_rehearsals_record_names_no_option_this_tool_lacks(tmp_path, adapter_frames):
    """The measurement tools' wording offers --allow-synthetic; the registration has no such option (mock day
    2026-12-17)."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    _rewrite(p, _survey_rows(_survey_head(p, synthetic={"bench": {}}), p["frames"]))
    with pytest.raises(ValueError, match="rehearsal's: it is never registered as a site") as exc:
        reg.main(argv)
    assert "--allow-synthetic" not in str(exc.value)


def test_a_record_cut_short_is_refused(tmp_path, adapter_frames):
    argv, p = _site_setup(tmp_path, adapter_frames)
    f = p["survey"] / "survey.jsonl"
    f.write_text(f.read_text() + '{"t": "state", "x": 1')
    from forklift_core.live import survey_record as sv

    sv._write_ok(f)  # noqa: SLF001
    p["report"].write_text(json.dumps({**p["body"], "raw": [{**r, "sha256": reg.sha256(p["survey"] / r["path"])}
                                                            for r in p["body"]["raw"]]}))
    with pytest.raises(ValueError, match="does not parse"):
        reg.main(argv)


@pytest.mark.parametrize("old", ["teleop", "observe"])
def test_the_old_two_record_form_is_not_taken(tmp_path, adapter_frames, old):
    """Lead decision 2026-12-03 (plan 2.6): the observation run and the teleop bridge lock the same device; a teleop
    record without scans cannot be mapped again."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    if old == "teleop":
        head = {k: v for k, v in _survey_head(p).items() if k != "survey"}
    else:
        head = {"t": "header", "schema": "observe_record/1", "tool": "real_observe.py", "synthetic": None}
    (p["survey"] / "old.jsonl").write_text(json.dumps(head) + "\n")
    body = {**p["body"], "raw": p["body"]["raw"] + [{"kind": old, "path": "old.jsonl",
                                                       "sha256": reg.sha256(p["survey"] / "old.jsonl")}]}
    p["report"].write_text(json.dumps(body))
    with pytest.raises(ValueError, match="old observation"):
        reg.main(argv)


def test_a_supplement_must_be_its_surveys_one_on_its_boot(tmp_path, adapter_frames):
    argv, p = _site_setup(tmp_path, adapter_frames[:12])
    names = ["survey.jsonl", "survey.jsonl.ok", "survey_sup1.jsonl", "survey_sup1.jsonl.ok"]
    sup_head = _survey_head(p, survey={**_survey_head(p)["survey"], "supplement": 1}, host_boot_id="boot-2")
    _rewrite(p, _survey_rows(sup_head, adapter_frames[12:], supplement=True), name="survey_sup1.jsonl", raw=names)
    with pytest.raises(ValueError, match="another boot"):
        reg.main(argv)
    sup_head = {**sup_head, "host_boot_id": "boot-1"}
    _rewrite(p, _survey_rows(sup_head, adapter_frames[12:], marks=1), name="survey_sup1.jsonl", raw=names)
    with pytest.raises(ValueError, match="marks"):
        reg.main(argv)


@pytest.mark.parametrize("survey, why", [({"name": "other-hall"}, "another survey"), ({"drive": 2}, "another survey"),
                                         ({"supplement": 2}, "not marked")])
def test_a_supplement_names_its_survey(tmp_path, adapter_frames, survey, why):
    """Codex C3c-2b sketch round 2 P2-5: the registration and the build share one pair rule (survey_record.pair_problem);
    another survey's supplement, on the same site, settings and boot, is not this survey's."""
    argv, p = _site_setup(tmp_path, adapter_frames[:12])
    names = ["survey.jsonl", "survey.jsonl.ok", "survey_sup1.jsonl", "survey_sup1.jsonl.ok"]
    sup_head = _survey_head(p, survey={**_survey_head(p)["survey"], "supplement": 1, **survey})
    _rewrite(p, _survey_rows(sup_head, adapter_frames[12:], supplement=True), name="survey_sup1.jsonl", raw=names)
    with pytest.raises(ValueError, match=why):
        reg.main(argv)


def test_the_site_files_bind_the_zone_and_the_fixed_objects(tmp_path, adapter_frames):
    """Plan 2.6: S10-A bounds = the report's zone = the site record's; the layout's fixed objects = the judged ones (a
    pallet moved keeps the row; a fixed object moved needs a new build)."""
    import yaml

    argv, p = _site_setup(tmp_path, adapter_frames)
    lay = yaml.safe_load(p["layout"].read_text())
    lay["pallets"][0]["xy"] = [4.0, 1.5]
    p["layout"].write_text(yaml.safe_dump(lay))
    assert reg.main(argv) == 0
    lay["fixed_objects"][0]["xy"] = [2.5, -1.5]
    p["layout"].write_text(yaml.safe_dump(lay))
    with pytest.raises(ValueError, match="fixed objects"):
        reg.main(argv)
    lay["fixed_objects"][0]["xy"] = [2.5, -2.0]
    p["layout"].write_text(yaml.safe_dump(lay))
    s10a = yaml.safe_load(p["s10a"].read_text())
    s10a["bounds"] = [-1.0, 8.0, -2.5, 2.5]
    p["s10a"].write_text(yaml.safe_dump(s10a))
    with pytest.raises(ValueError, match="bounds_mismatch"):
        reg.main(argv)


def test_registrations_hold_one_lock_from_reading_to_replacing(tmp_path, adapter_frames, monkeypatch):
    """Plan 2.6 (Codex plan round 5 P3): a registration that read the registry before another wrote it must not write
    its old copy over the other's row -- the lock covers read to replace, and the replace is one rename."""
    import threading

    argv, p = _site_setup(tmp_path, adapter_frames)
    scene = reg.entry(_manifest(), _report(), folder="fa", start=[0, 0, 0], name="line_m")
    real_read = reg.read
    entered = threading.Event()
    release = threading.Event()

    def slow_read(path, **kw):
        book = real_read(path, **kw)
        if threading.current_thread().name == "site":
            entered.set()
            release.wait(5.0)
        return book

    monkeypatch.setattr(reg, "read", slow_read)
    t = threading.Thread(target=reg.main, args=(argv,), name="site")
    t.start()
    assert entered.wait(30.0)

    def other():
        with reg.locked(p["book"]):
            reg.write(p["book"], reg.put(real_read(p["book"], missing_ok=True), scene))

    o = threading.Thread(target=other)
    o.start()
    o.join(0.3)
    assert o.is_alive()  # waits for the site registration's lock
    release.set()
    t.join(30.0)
    o.join(5.0)
    names = sorted(r["name"] for r in real_read(p["book"])["bundles"])
    assert names == ["hall_tsq", "line_m"]
    left = [f.name for f in tmp_path.iterdir() if f.name.startswith("bundles.yaml.") and f.name != "bundles.yaml.lock"]
    assert left == []  # no temporary file left (the .lock stays)


def test_a_report_given_through_a_link_is_read_and_kept_at_its_target(tmp_path, adapter_frames):
    """Codex 7c-2a round 2 P3: one resolved path for the sources and the row."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    link = p["root"] / "report_link.json"
    link.symlink_to(p["report"])
    argv[argv.index("--report") + 1] = str(link)
    assert reg.main(argv) == 0
    assert reg.read(p["book"])["bundles"][0]["survey_report"]["path"] == "hall_s1/site_survey_b1.json"


def test_a_report_outside_the_bundle_root_is_refused(tmp_path, adapter_frames):
    argv, p = _site_setup(tmp_path, adapter_frames)
    outside = tmp_path / "site_survey_b1.json"
    outside.write_text(p["report"].read_text())
    for n in ("survey.jsonl", "survey.jsonl.ok"):
        (tmp_path / n).write_text((p["survey"] / n).read_text())
    argv[argv.index("--report") + 1] = str(outside)
    with pytest.raises(ValueError, match="not under the bundle root"):
        reg.main(argv)


def test_a_scene_row_without_its_scene_hash_stays_an_error():
    """Codex 7c-2a round 1: the launcher must not read a broken scene row as no row (exit 3 -> online mapping)."""
    book = {"bundles": [{"name": "line_m", "scen_sha256": "s" * 64, "encoder_model": "team_spec_quantized"}]}
    with pytest.raises(KeyError):
        reg.lookup(book, "s" * 64, "team_spec_quantized")


def test_a_gyro_heading_survey_is_not_an_operating_bundle():
    """Gyro plan v5 A5 (Codex P2): rows are keyed by scene and encoder model, and the console runs the steering heading;
    a gyro survey (the C-a comparison) would replace its scene's steering row."""
    for extra in ({"odometry_heading": "gyro"}, {"gyro_model": "config/gyro_model_d435i_static_20261023.yaml"}):
        m = _manifest()
        m["run"]["arguments"].update(extra)
        with pytest.raises(ValueError, match="gyro"):
            reg.entry(m, _report(), folder="f", start=[0, 0, 0], name="line_m")


def _reframe(frame_b64, **head):
    """TEST ONLY: one adapter frame with its head changed (``None`` removes a key)."""
    import base64

    from forklift_core.sensors import scan_feed as sf

    h, r, i = sf.decode_frame(base64.b64decode(frame_b64))
    for k, v in head.items():
        if v is None:
            h.pop(k, None)
        else:
            h[k] = v
    return base64.b64encode(sf.encode_frame(h, r, i)).decode("ascii")


@pytest.mark.parametrize("head, why", [
    # the survey socket on the raw stream: the feed accepts it, SLAM takes nothing (Codex code review P2)
    (dict(stamp_kind="call_start", first_beam_mono_ns=None, last_beam_mono_ns=None, source=None), "SLAM takes"),
    (dict(synthetic=True), "synthetic"),
])
def test_the_scans_must_be_the_real_sdk_stream(tmp_path, adapter_frames, head, why):
    argv, p = _site_setup(tmp_path, adapter_frames)
    frames = [(ns, _reframe(f, **head)) for ns, f in adapter_frames]
    _rewrite(p, _survey_rows(_survey_head(p), frames))
    with pytest.raises(ValueError, match=why):
        reg.main(argv)


def test_a_raw_record_reached_through_a_link_is_refused(tmp_path, adapter_frames):
    """Plan 2.6 (Codex code review P2): a link under the report's folder could change after the registration."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    real = p["survey"] / "store"  # under the report's folder, but reached through links
    real.mkdir()
    for n in ("survey.jsonl", "survey.jsonl.ok"):
        (p["survey"] / n).rename(real / n)
        (p["survey"] / n).symlink_to(real / n)
    with pytest.raises(ValueError, match="through a link"):
        reg.main(argv)


def test_a_registry_named_through_a_link_is_one_registry(tmp_path, adapter_frames):
    """Codex code review P2: the link and its target share one lock, and the replace keeps the link."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    reg.write(p["book"], {"bundles": [reg.entry(_manifest(), _report(), folder="fa", start=[0, 0, 0], name="line_m")]})
    alias = tmp_path / "current.yaml"
    alias.symlink_to(p["book"])
    argv[1] = str(alias)
    assert reg.main(argv) == 0
    assert alias.is_symlink()
    assert sorted(r["name"] for r in reg.read(p["book"])["bundles"]) == ["hall_tsq", "line_m"]
    assert not Path(str(alias) + ".lock").exists() and Path(str(p["book"]) + ".lock").exists()


def test_the_survey_must_have_driven_with_the_chassis_urdf_registered(tmp_path, adapter_frames):
    """Codex code review P2: parameters.yaml's hash does not cover the URDF's rear axle."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    _rewrite(p, _survey_rows(_survey_head(p, chassis_urdf={"sha256": "0" * 64}), p["frames"]))
    with pytest.raises(ValueError, match="another chassis URDF"):
        reg.main(argv)


@pytest.mark.parametrize("spelling", ["../hall_s1/survey.jsonl", "./survey.jsonl", "x/../survey.jsonl",
                                      ".//survey.jsonl"])
def test_a_raw_path_is_one_plain_spelling(tmp_path, adapter_frames, spelling):
    """Codex code re-review P2: ``x/../`` through a link resolved to the same file as its normalised spelling."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    (p["survey"] / "x").mkdir()
    p["report"].write_text(json.dumps({**p["body"], "raw": [{**r, "path": spelling} if r["path"] == "survey.jsonl"
                                                            else r for r in p["body"]["raw"]]}))
    with pytest.raises(ValueError, match="plain path"):
        reg.main(argv)


def test_the_header_checked_is_the_header_of_the_bytes_hashed(tmp_path, adapter_frames, monkeypatch):
    """Codex code re-review P2: the registered bytes (the report's hash, the .ok) carry another URDF's header; a header
    read apart from them (here: an earlier version, as a file replaced between two reads) must not stand in."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    good = reg._header(p["survey"] / "survey.jsonl")
    _rewrite(p, _survey_rows(_survey_head(p, chassis_urdf={"sha256": "0" * 64}), p["frames"]))
    monkeypatch.setattr(reg, "_header", lambda path: good if path.name == "survey.jsonl" else {})
    with pytest.raises(ValueError, match="another chassis URDF"):
        reg.main(argv)


def test_the_marker_and_the_urdf_are_each_judged_on_one_read(tmp_path, adapter_frames, monkeypatch):
    """Codex code re-review 3 P2: the .ok's hash and what it names, and the URDF's rear offset and its hash, each come
    from one read -- a file replaced between two reads cannot pair one version's hash with another's content."""
    import forklift_core.live.real_run as rr

    argv, p = _site_setup(tmp_path, adapter_frames)
    real_sha, real_ref = reg.sha256, rr.chassis_reference
    seen = []

    def sha(path):
        assert not str(path).endswith((".ok", ".urdf")), path  # hashed from the bytes already read
        return real_sha(path)

    def ref(urdf):
        seen.append(urdf)
        return real_ref(urdf)

    monkeypatch.setattr(reg, "sha256", sha)
    monkeypatch.setattr(rr, "chassis_reference", ref)
    assert reg.main(argv) == 0
    assert seen and all(isinstance(u, bytes) for u in seen)


def test_the_window_must_hold_the_survey(tmp_path, adapter_frames):
    """Codex code re-review 4 P2: an end before the start, or SDK scans only outside the window, is no survey."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    rows = _survey_rows(_survey_head(p), p["frames"])
    for r in rows:
        if r.get("t") == "survey_start":
            r["host_ns"], start = p["frames"][-1][0] + 5_000_000, r["host_ns"]
    for r in rows:
        if r.get("t") == "survey_end":
            r["host_ns"] = start
    _rewrite(p, rows)
    with pytest.raises(ValueError, match="not after its survey_start"):
        reg.main(argv)
    rows = _survey_rows(_survey_head(p), p["frames"])
    last = p["frames"][-1][0]
    for r in rows:  # the window after every scan: the scans were all recorded before the button
        if r.get("t") == "survey_start":
            r["host_ns"] = last + 1_000_000
        elif r.get("t") == "survey_end":
            r["host_ns"] = last + 2_000_000
    _rewrite(p, rows)
    with pytest.raises(ValueError, match="between its survey_start and survey_end"):
        reg.main(argv)


def test_the_vehicle_settings_are_read_once(tmp_path, adapter_frames, monkeypatch):
    """Codex code re-review 4 P2: the URDF and the calibration id come from one read of vehicle.yaml."""
    from pathlib import Path as P

    argv, p = _site_setup(tmp_path, adapter_frames)
    real_bytes, real_text = P.read_bytes, P.read_text
    reads = []

    def counting(self):
        if self.name == "vehicle.yaml":
            reads.append(self)
        return real_bytes(self)

    def text(self, *a, **k):
        assert self.name != "vehicle.yaml", "read again as text"
        return real_text(self, *a, **k)

    monkeypatch.setattr(P, "read_bytes", counting)
    monkeypatch.setattr(P, "read_text", text)
    assert reg.main(argv) == 0
    assert len(reads) == 1


def test_each_record_needs_its_own_scans_and_the_supplement_follows_the_survey(tmp_path, adapter_frames):
    """Codex code re-review 5 P2: the main drive's scans cannot come from the supplement alone, and a supplement made
    before its survey is not one."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    frames = p["frames"]
    head = _survey_head(p)
    main = _survey_rows(head, frames)
    last = frames[-1][0]
    for r in main:  # every main scan before its button
        if r.get("t") == "survey_start":
            r["host_ns"] = last + 1_000_000
        elif r.get("t") == "survey_end":
            r["host_ns"] = last + 2_000_000
    _write_survey(p["survey"] / "survey.jsonl", main)
    later = [(ns + 10**10, f) for ns, f in frames]
    sup_head = {**head, "survey": {**head["survey"], "supplement": 1}}
    _write_survey(p["survey"] / "survey_sup1.jsonl", _survey_rows(sup_head, later, supplement=True))
    raw = ("survey.jsonl", "survey.jsonl.ok", "survey_sup1.jsonl", "survey_sup1.jsonl.ok")
    p["report"].write_text(json.dumps(_report_for(p, list(raw))))
    with pytest.raises(ValueError, match="each survey record needs"):
        reg.main(argv)
    _write_survey(p["survey"] / "survey.jsonl", _survey_rows(head, later))  # the main drive after its supplement
    _write_survey(p["survey"] / "survey_sup1.jsonl", _survey_rows(sup_head, frames, supplement=True))
    p["report"].write_text(json.dumps(_report_for(p, list(raw))))
    with pytest.raises(ValueError, match="not after its survey's survey_end"):
        reg.main(argv)


# --- real survey plan 2.7-2 (C3b): the operating registry and durable writes ------------------------------------------
@pytest.mark.parametrize("cmd", ["add-site", "mark"])
def test_an_operating_registry_takes_no_direct_writes(tmp_path, adapter_frames, cmd):
    """Plan 2.7-2 (Codex C3 round 4 P2): the operating registry is written by the registration tool alone (candidate
    check, journal, pointer); add / add-site / mark refuse one marked ``operating: true`` and leave it as it was."""
    import yaml

    argv, p = _site_setup(tmp_path, adapter_frames)
    p["book"].write_text(yaml.safe_dump({"operating": True, "bundles": []}))
    before = p["book"].read_bytes()
    if cmd == "mark":
        argv = ["mark", str(p["book"]), "--name", "x", "--relocalizable", "no"]
    with pytest.raises(ValueError, match="operating_registry"):
        reg.main(argv)
    assert p["book"].read_bytes() == before


def test_add_site_and_the_candidate_check_are_one_function(tmp_path, adapter_frames):
    """The registration tool checks its candidate with add-site's own checks (Codex C3 round 5 P1: the raw records,
    the scan source, the fixed objects, the zone and the start -- not site_entry alone)."""
    argv, p = _site_setup(tmp_path, adapter_frames)
    kw = {"name": "hall_tsq", "bundle": p["bundle"], "report": p["report"], "site_record": p["record"],
          "layout_bytes": p["layout"].read_bytes(), "s10a": p["s10a"], "vehicle": REPO / "config/real/vehicle.yaml",
          "lidar": LIDAR_TEST}
    row = reg.candidate_site_row(**kw)
    assert reg.main(argv) == 0
    assert reg.read(p["book"])["bundles"] == [row]
    # a raw record changed after the report is refused by the candidate check too (check_site_sources)
    survey = p["survey"] / "survey.jsonl"
    survey.write_text(survey.read_text() + "\n")
    with pytest.raises(ValueError):
        reg.candidate_site_row(**kw)


def test_a_durable_write_says_when_the_replace_happened_but_was_not_synced(tmp_path, monkeypatch):
    """Codex C3b round 1 P2: os.replace can succeed and the folder's fsync fail -- the caller must know the file was
    replaced (the registry: exit 7, the pending marker kept), not read it as nothing written."""
    target = tmp_path / "f.yaml"
    target.write_bytes(b"old")
    real_fsync = os.fsync
    calls = []

    def fsync(fd):
        calls.append(fd)
        if len(calls) == 2:  # the file's fsync passes; the folder's after the replace fails
            raise OSError("folder fsync")
        return real_fsync(fd)

    monkeypatch.setattr(reg.os, "fsync", fsync)
    with pytest.raises(reg.ReplacedNotSynced):
        reg.durable_write(target, b"new")
    assert target.read_bytes() == b"new"

    def no_replace(a, b):
        raise OSError("replace")

    monkeypatch.setattr(reg.os, "replace", no_replace)
    with pytest.raises(OSError) as err:
        reg.durable_write(target, b"newer")
    assert not isinstance(err.value, reg.ReplacedNotSynced) and target.read_bytes() == b"new"
    assert [f.name for f in tmp_path.iterdir()] == ["f.yaml"]  # no temporary file left behind
