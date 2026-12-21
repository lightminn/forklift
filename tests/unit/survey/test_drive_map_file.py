"""survey/drive_map_file.py (drive-to-spot plan D7, PR-E): a build judged by its report (not the exit code), the
drive_map/1 file written from it, and that file checked against the report every time it is read."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import drive_map_fixture as fx  # noqa: E402

from forklift_core.survey import drive_map_file as dmf  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import goto_drive as gd  # noqa: E402


def whats(items):
    return [i["what"] for i in items]


def test_a_clean_build_is_drivable_with_its_zone_start_and_bound_end(tmp_path):
    folder = fx.make_build(tmp_path)
    r = dmf.judge_build(folder, 1, fx.read_bundle)
    assert r["drivable"] and r["refusals"] == [] and r["warnings"] == []
    assert r["map_id"] == fx.MAP and r["zone"] == fx.ZONE and r["start_pose"] == fx.START
    assert r["end_pose"] == fx.END and r["bundle"] == str(tmp_path / "room_s1b1")


def test_a_failed_quality_check_bound_to_the_build_is_a_warning_and_still_drivable(tmp_path):
    rep = fx.report(ok=False, reasons=["l4_not_passed"])
    rep["l4"].update(verdict="fail", reason="not_localized")
    r = dmf.judge_build(fx.make_build(tmp_path, rep=rep), 1, fx.read_bundle)
    assert r["drivable"] and whats(r["warnings"]) == ["l4_failed"]


@pytest.mark.parametrize("why, kw, expect", [
    ("no report", {}, "no_report"),
    ("no bundle", {"bundle": False}, "no_map"),
    ("a refusal with the map written", {"rep": "changed_input"}, "input_changed"),
    ("another map's report", {"rep": "other_map"}, "map_id"),
    ("no start", {"rep": "no_start"}, "start_pose_missing"),
])
def test_what_refuses_the_drive_mode(tmp_path, why, kw, expect):
    if kw.get("rep") == "changed_input":
        kw["rep"] = fx.report(ok=False, reasons=["input_changed"])
    elif kw.get("rep") == "other_map":
        kw["rep"] = fx.report(map_id="9" * 64)
    elif kw.get("rep") == "no_start":
        kw["rep"] = fx.report(start_pose=None)
    folder = fx.make_build(tmp_path, **kw)
    if why == "no report":
        (folder / "site_survey_b1.json").unlink()
    r = dmf.judge_build(folder, 1, fx.read_bundle)
    if why == "another map's report":  # the bundle says one map, the report another
        (tmp_path / "room_s1b1" / "manifest.json").write_text(json.dumps({"map_id": fx.MAP}))
        r = dmf.judge_build(folder, 1, fx.read_bundle)
    assert not r["drivable"] and expect in whats(r["refusals"]), (why, r["refusals"])


def test_the_end_is_left_out_unless_the_report_binds_a_final_report_without_end_problems(tmp_path):
    assert dmf.judge_build(fx.make_build(tmp_path / "a", end=None), 1, fx.read_bundle)["end_pose"] is None
    assert dmf.judge_build(fx.make_build(tmp_path / "b", end_problems=["moving"]), 1,
                           fx.read_bundle)["end_pose"] is None
    folder = fx.make_build(tmp_path / "c")
    (folder / "b1" / "final" / "build_report.json").write_text("{}")  # not the bytes the report bound
    r = dmf.judge_build(folder, 1, fx.read_bundle)
    assert r["end_pose"] is None and r["drivable"]


def test_the_written_file_reads_back_through_the_client_and_is_bound_to_its_report(tmp_path):
    folder = fx.make_build(tmp_path)
    path = tmp_path / dmf.FILE
    meta = dmf.write_drive_map(dmf.judge_build(folder, 1, fx.read_bundle), path)
    assert meta["bundle"] == "room_s1b1" and meta["report"] == "room_s1/site_survey_b1.json"
    back = gd.read_drive_map(path)
    assert back["bundle"] == str(tmp_path / "room_s1b1") and back["start_pose"] == tuple(fx.START)
    assert back["end_pose"] == tuple(fx.END) and back["zone"] == fx.ZONE
    assert not list(tmp_path.glob(dmf.FILE + ".*"))  # no temporary left


def test_a_drive_map_widened_or_bound_to_a_changed_report_is_refused_on_read(tmp_path):
    folder = fx.make_build(tmp_path)
    path = tmp_path / dmf.FILE
    meta = dmf.write_drive_map(dmf.judge_build(folder, 1, fx.read_bundle), path)
    wide = dict(meta, zone=[-5.0, 9.0, -5.0, 9.0])
    path.write_text(json.dumps(wide))
    with pytest.raises(ValueError, match="zone_not_the_report"):
        gd.read_drive_map(path)
    path.write_text(json.dumps(meta))
    gd.read_drive_map(path)
    (folder / "site_survey_b1.json").write_text((folder / "site_survey_b1.json").read_text() + " ")
    with pytest.raises(ValueError, match="report_changed"):
        gd.read_drive_map(path)
    path.write_text(json.dumps({k: v for k, v in meta.items() if k != "report"}))
    with pytest.raises(ValueError, match="no_report_binding"):
        gd.read_drive_map(path)


def test_an_undrivable_build_writes_no_file(tmp_path):
    folder = fx.make_build(tmp_path, bundle=False)
    with pytest.raises(ValueError):
        dmf.write_drive_map(dmf.judge_build(folder, 1, fx.read_bundle), tmp_path / dmf.FILE)
    assert not (tmp_path / dmf.FILE).exists()


def test_the_client_refuses_an_infinite_zone(tmp_path):
    folder = fx.make_build(tmp_path)
    path = tmp_path / dmf.FILE
    meta = dmf.write_drive_map(dmf.judge_build(folder, 1, fx.read_bundle), path)
    path.write_text(json.dumps(dict(meta, zone=[-1.0, float("inf"), -1.0, 1.0])))
    with pytest.raises(ValueError, match="zone"):
        gd.read_drive_map(path)


def test_on_read_a_refused_report_or_an_end_not_the_bound_ones_is_refused(tmp_path):
    """Codex E r2 P2-5: the file's report is judged again, and its end read again from the bound final report."""
    folder = fx.make_build(tmp_path)
    path = tmp_path / dmf.FILE
    meta = dmf.write_drive_map(dmf.judge_build(folder, 1, fx.read_bundle), path)
    path.write_text(json.dumps(dict(meta, end_pose=[10.0, 20.0, 0.0])))
    with pytest.raises(ValueError, match="end_not_the_report"):
        gd.read_drive_map(path)
    refused = fx.report(ok=False, reasons=["input_changed"])
    raw = json.dumps(refused).encode()
    (folder / "site_survey_b1.json").write_bytes(raw)
    import hashlib

    path.write_text(json.dumps(dict(meta, report_sha256=hashlib.sha256(raw).hexdigest())))
    with pytest.raises(ValueError, match="report_refused:input_changed"):
        gd.read_drive_map(path)
