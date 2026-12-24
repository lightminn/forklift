"""The shared judgement of a real site survey report (docs/plans/2026-12-05-survey-map-warn-not-refuse.md 1.1, 2.1-2.2):
a quality verdict bound to this build that failed is a warning; no map, a changed input, a verdict not bound to this
build, a broken block or a check not run is a refusal with the way to fix it."""

from __future__ import annotations

import copy

import pytest

from forklift_core.live import real_site as rs

MAP = "a" * 64
FIT = "b" * 64


def report(**over) -> dict:
    """A judgement-2 report whose every check passed on ``MAP``."""
    erase = {"verdict": "pass", "reasons": [], "map_id": MAP, "fixed_objects_sha256": "c" * 64,
             "evidence": {"mask_sha256": "d" * 64, "final_map_id": MAP, "inputs": {"mask.json": "e" * 64},
                          "two_percent": {"kind": "first_fit", "map_id": "f" * 64}, "alignment": None,
                          "supplement": None}}
    out = {"kind": rs.SITE_REPORT_KIND, "judgement": 2, "ok": True, "reasons": [], "map_id": MAP,
           "fixed_objects_sha256": "c" * 64,
           "fit": {"sha256": FIT, "ok": True, "transform": [0.01, 0.0, 0.0], "origin_rear": [0.0, 0.0, 0.0],
                   "limits": {"position_m": 0.10, "yaw_rad": 0.0873}},
           "site_check": {"map_id": MAP, "fit_sha256": FIT, "problems": [], "position_max_m": 0.02,
                          "yaw_max_rad": 0.01, "limits": {"position_m": 0.10, "yaw_rad": 0.0524},
                          "loo": {"ok": True, "position_max_m": 0.02, "yaw_max_rad": 0.01},
                          "direct": {"ok": True, "position_max_m": 0.015, "yaw_max_rad": 0.005},
                          "start": {"ok": True, "position_m": 0.01, "yaw_rad": 0.0,
                                    "limits": {"position_m": 0.10, "yaw_rad": 0.0873}}},
           "l4": {"verdict": "pass", "stage": "run", "reason": None, "map_id": MAP},
           "erase": erase}
    for k, v in over.items():
        out[k] = v
    return out


def judge(r, map_id=MAP):
    return rs.survey_judgement(r, map_id)


def whats(items) -> list:
    return [i["what"] for i in items]


def test_a_clean_report_is_registrable_without_warnings():
    assert judge(report()) == ([], [])


@pytest.mark.parametrize("names, told", [(["odometry_break", "marks_unused"], ["odometry_break", "marks_unused"]),
                                         (None, []), ([3, "start_moved"], ["start_moved"])])
def test_a_drives_own_problems_are_a_warning_that_names_them(names, told):
    r = report(ok=False, reasons=["survey_problems"], build_problems=names)
    assert judge(r) == ([], [{"what": "survey_problems", "source": "survey", "reasons": told}])


def test_quality_failures_bound_to_this_build_are_warnings_with_figures():
    r = report(ok=False, reasons=["fit_not_ok", "site_check_not_ok", "l4_not_passed", "erase_not_passed"])
    r["fit"].update(ok=False, transform=[0.12, 0.05, 0.1])
    r["site_check"]["start"].update(ok=False, position_m=0.13)
    r["l4"].update(verdict="fail", reason="not_localized")
    r["erase"].update(verdict="fail", reasons=["person_suspected", "alignment_lost"])
    refusals, warnings = judge(r)
    assert refusals == []
    assert whats(warnings) == ["fit_not_ok", "site_check_not_ok", "l4_failed", "erase_not_passed"]
    fit, chk, l4, erase = warnings
    assert all(w["source"] == "survey" for w in warnings)
    assert fit["placement_m"] == pytest.approx(0.13) and fit["placement_rad"] == pytest.approx(0.1)
    assert fit["limits"] == {"placement_m": 0.10, "placement_rad": 0.0873}
    assert chk["start_m"] == 0.13 and chk["position_max_m"] == 0.02 and chk["limits"]["start_m"] == 0.10
    assert l4["reason"] == "not_localized" and l4["stage"] == "run"
    assert erase["reasons"] == ["person_suspected", "alignment_lost"]
    assert all("which" not in w for w in warnings)


def test_an_unjudged_precheck_l4_is_a_no_verdict_warning():
    """The first survey before lidar.yaml is settled: L4 ran on this build's inputs with too little to judge."""
    r = report(ok=False, reasons=["l4_not_passed"])
    r["l4"] = {"verdict": "unjudged", "stage": "precheck", "reason": "too_few_scene_scans", "map_id": MAP}
    refusals, warnings = judge(r)
    assert refusals == [] and whats(warnings) == ["l4_unjudged"] and warnings[0]["reason"] == "too_few_scene_scans"


@pytest.mark.parametrize("stage, verdict", [("precheck", "pass"), (None, "pass"), ("later", "fail"),
                                            ("run", "maybe"), ("run", None)])
def test_an_l4_stage_and_verdict_the_check_never_writes_is_unreadable(stage, verdict):
    r = report()
    r["l4"].update(stage=stage, verdict=verdict)
    assert whats(judge(r)[0]) == ["report_unreadable"]


@pytest.mark.parametrize("reason, fix", [
    ("no_scans", "resurvey"), ("final_build_not_ok", "rebuild"), ("records_changed", "rebuild"),
    ("settings_changed", "restore_settings"), ("settings_not_the_copies", "restore_settings"),
    ("records_settings_mismatch", "restore_settings"), ("input_changed", "rebuild"),
    ("site_layout_changed", "rebuild"), ("site_record_changed", "restore_record"), ("l4_inputs_mismatch", "rebuild"),
    ("check_map_mismatch", "rebuild"), ("check_layout_mismatch", "rebuild"), ("erase_unbound", "rebuild"),
    ("site_check_unbound", "rebuild"), ("erase_not_run", "rebuild")])
def test_no_map_a_changed_input_or_an_unbound_verdict_refuses_with_its_fix(reason, fix):
    refusals, _ = judge(report(ok=False, reasons=[reason]))
    assert {"what": reason, "fix": fix} in refusals


def test_an_unknown_top_reason_or_an_erase_reason_at_the_top_is_refused():
    assert whats(judge(report(ok=False, reasons=["brand_new"]))[0]) == ["report_reason_unknown:brand_new"]
    # judgement 2 keeps the erase reasons in the erase block only
    assert whats(judge(report(ok=False, reasons=["person_suspected"]))[0]) == ["report_reason_unknown:person_suspected"]


def test_the_report_flags_are_not_trusted():
    r = report(ok=False, reasons=["no_scans"], registrable=True, refusals=[], warnings=[])
    assert whats(judge(r)[0]) == ["no_scans"]
    r = report(registrable=False)
    r["l4"].update(verdict="fail", reason="not_localized")
    assert judge(r)[0] == [] and whats(judge(r)[1]) == ["l4_failed"]  # the blocks speak, not ok / reasons


@pytest.mark.parametrize("block", ["l4", "erase", "site_check"])
def test_a_check_of_another_map_is_refused(block):
    r = report()
    r[block]["map_id"] = "9" * 64
    if block == "erase":
        r[block]["evidence"]["final_map_id"] = "9" * 64  # the block's own form stays consistent
    assert whats(judge(r)[0]) == ["check_map_mismatch"]


def test_the_report_must_be_of_the_expected_map():
    assert whats(judge(report(), map_id="9" * 64)[0]) == ["map_id"]
    assert whats(judge(report(), map_id=None)[0]) == ["map_id"]


@pytest.mark.parametrize("verdict, what", [("not_run", "erase_not_run"), ("unbound", "erase_unbound")])
def test_an_erase_check_not_run_or_unbound_is_refused(verdict, what):
    r = report()
    r["erase"] = {"verdict": verdict, "map_id": None}
    assert whats(judge(r)[0]) == [what]


@pytest.mark.parametrize("change", [
    lambda e: e.update(verdict="pass", reasons=["person_suspected"]),  # a pass with reasons
    lambda e: e.update(verdict="sometimes"),
    lambda e: e["evidence"].update(final_map_id="9" * 64)])
def test_a_broken_erase_block_is_refused_by_the_shared_form_check(change):
    r = report()
    change(r["erase"])
    assert whats(judge(r)[0]) == ["erase_unbound"]


@pytest.mark.parametrize("change", [
    lambda c, f: c.update(fit_sha256="9" * 64),  # judged on another fit
    lambda c, f: (c.pop("fit_sha256"), f.pop("sha256")),  # both missing: never None == None
    lambda c, f: c.update(problems=[["records_changed"]]),
    lambda c, f: c.pop("problems")])
def test_a_site_check_not_bound_to_this_fit_is_refused(change):
    r = report()
    change(r["site_check"], r["fit"])
    assert "site_check_unbound" in whats(judge(r)[0])


def test_a_site_check_whose_start_alone_failed_is_a_warning():
    r = report()
    r["site_check"]["start"].update(ok=False, position_m=0.12, yaw_rad=0.02)
    refusals, warnings = judge(r)
    assert refusals == [] and whats(warnings) == ["site_check_not_ok"] and warnings[0]["start_m"] == 0.12


@pytest.mark.parametrize("j, what", [(None, "judgement_unsupported"), ("2", "judgement_unsupported"),
                                     (3, "judgement_unsupported"), (True, "judgement_unsupported")])
def test_only_judgement_2_is_read(j, what):
    assert whats(judge(report(judgement=j))[0]) == [what]


def test_new_fields_without_the_judgement_are_refused():
    r = report(registrable=True)
    del r["judgement"]
    assert whats(judge(r)[0]) == ["judgement_missing"]


def legacy(**over) -> dict:
    out = {"kind": rs.SITE_REPORT_KIND, "ok": True, "reasons": [], "map_id": MAP,
           "l4": {"verdict": "pass", "map_id": MAP}, "erase": {"verdict": "pass", "map_id": MAP},
           "site_check": {"map_id": MAP}}
    out.update(over)
    return out


def test_an_older_report_is_taken_only_under_the_whole_older_rule():
    assert judge(legacy()) == ([], [])
    assert judge(legacy(ok=False, reasons=["fit_not_ok"]))[0][0]["what"].startswith("legacy:")
    for block in ("l4", "erase"):
        r = legacy()
        r[block] = {"verdict": "fail", "map_id": MAP}
        assert judge(r)[0] and judge(r)[0][0]["fix"] == "rebuild"
    r = legacy()
    r["site_check"] = {"map_id": "9" * 64}
    assert judge(r)[0]


def test_one_refusal_line_puts_a_resurvey_before_a_rebuild():
    refusals, _ = judge(report(ok=False, reasons=["check_map_mismatch", "no_scans", "settings_changed"]))
    first = rs.refusal_first(refusals)
    assert first == {"what": "no_scans", "fix": "resurvey"} and rs.FIX_HINT["resurvey"]
    refusals, _ = judge(report(ok=False, reasons=["check_map_mismatch", "settings_changed"]))
    assert rs.refusal_first(refusals)["fix"] == "restore_settings"


def test_warnings_merge_once_per_what_and_which():
    have = [{"what": "start", "source": "registry", "start_m": 0.2}]
    rs.merge_warnings(have, [{"what": "start", "source": "c6", "start_m": 0.3},
                             {"what": "config_changed", "source": "c6", "which": "lidar"},
                             {"what": "config_changed", "source": "c6", "which": "chassis"},
                             {"what": "config_changed", "source": "c6", "which": "lidar"}])
    assert [(w["what"], w.get("which"), w["source"]) for w in have] == [
        ("start", None, "registry"), ("config_changed", "lidar", "c6"), ("config_changed", "chassis", "c6")]


def test_the_judgement_does_not_change_the_report():
    r = report(ok=False, reasons=["fit_not_ok"])
    before = copy.deepcopy(r)
    judge(r)
    assert r == before


@pytest.mark.parametrize("change", [
    lambda f, c: f.pop("ok"), lambda f, c: f.update(ok="yes"), lambda f, c: f.update(transform=[0.1, 0.0]),
    lambda f, c: f.update(transform=[float("nan"), 0.0, 0.0]), lambda f, c: f.pop("limits"),
    lambda f, c: c.pop("loo"), lambda f, c: c["direct"].update(ok=None), lambda f, c: c["loo"].pop("position_max_m"),
    lambda f, c: c["start"].update(yaw_rad="0.1"), lambda f, c: c["start"].pop("limits"),
    lambda f, c: c.update(limits={"position_m": 0.0, "yaw_rad": 0.05}), lambda f, c: c.pop("yaw_max_rad"),
    lambda f, c: c["direct"].update(position_max_m=0.12)])  # the summary is not the worst of the two (round 2 P2)
def test_a_fit_or_site_check_block_missing_its_verdict_or_figures_is_unreadable(change):
    """Codex code round 1 P1-1: a broken block is no verdict to warn with."""
    r = report()
    change(r["fit"], r["site_check"])
    assert "report_unreadable" in whats(judge(r)[0])


@pytest.mark.parametrize("change, what", [
    (lambda f, c: f.update(transform=[0.12, 0.0, 0.0]), "fit_not_ok"),  # ok True, placement over the limit
    (lambda f, c: (c.update(position_max_m=0.12), c["loo"].update(position_max_m=0.12)), "site_check_not_ok"),
    (lambda f, c: (c.update(yaw_max_rad=0.06), c["direct"].update(yaw_max_rad=0.06)), "site_check_not_ok"),
    (lambda f, c: c["start"].update(position_m=0.11), "site_check_not_ok")])
def test_a_figure_over_its_limit_warns_whatever_the_verdict_says(change, what):
    r = report()
    change(r["fit"], r["site_check"])
    refusals, warnings = judge(r)
    assert refusals == [] and whats(warnings) == [what]


def test_an_erase_judged_on_other_fixed_objects_is_refused():
    """Codex code round 1 P1-2."""
    r = report()
    r["erase"]["fixed_objects_sha256"] = "9" * 64
    assert whats(judge(r)[0]) == ["check_layout_mismatch"]


def test_an_unknown_erase_reason_is_refused_by_name():
    r = report()
    r["erase"].update(verdict="fail", reasons=["person_suspected", "brand_new"])
    assert whats(judge(r)[0]) == ["report_reason_unknown:brand_new"]


def test_the_erase_warning_counts_what_each_finding_names():
    r = report()
    r["erase"].update(verdict="fail", reasons=["zone_occupancy_lost", "person_suspected"],
                      zone_occupancy_lost=[[1, 2], [3, 4]], suspects=[{"exempt": None}, {"exempt": "marked"}],
                      metrics={"mask_residual": 7})
    _, warnings = judge(r)
    cells = warnings[0]["cells"]
    assert cells["zone_occupancy_lost"] == 2 and cells["suspects"] == 1 and cells["mask_residual"] == 7
    assert cells["alignment_uncovered"] is None and cells["supplement_cleared_other"] is None


def test_malformed_warnings_are_dropped_not_raised():
    have = [{"what": "start", "source": "registry"}]
    rs.merge_warnings(have, ["x", {"what": 3}, {"what": "config_changed", "which": 5},
                             {"what": "config_changed", "which": "lidar", "source": "c6"}])
    assert [(w["what"], w.get("which")) for w in have] == [("start", None), ("config_changed", "lidar")]


def test_the_build_names_an_erase_reason_it_does_not_know():
    """Codex code round 2 P2: the build replaces a broken block by ``unbound`` and lists the unknown reasons."""
    r = report(ok=False, reasons=["erase_unbound"])
    r["erase"] = {"verdict": "unbound", "map_id": None, "unknown_reasons": ["brand_new"]}
    assert whats(judge(r)[0]) == ["erase_unbound", "report_reason_unknown:brand_new"]


def test_the_check_warning_carries_the_figures_that_raised_it():
    r = report()
    r["site_check"].update(position_max_m=0.12)
    r["site_check"]["direct"].update(position_max_m=0.12)
    _, warnings = judge(r)
    assert warnings[0]["position_max_m"] == 0.12


def test_a_survey_without_marks_is_a_warning_and_half_a_block_still_none():
    """An autonomous survey from the start T presses no mark (2026-12-22): unchecked, told as a warning."""
    r = report(ok=False, reasons=["fit_not_ok", "site_check_not_ok"])
    r["fit"].update(ok=False, transform=[0.0, 0.0, 0.0])
    none = {"ok": False, "points": 0, "marks": {}, "why": "no_marks", "limits": {"position_m": 0.10, "yaw_rad": 0.0524}}
    r["site_check"].update(points=0, position_max_m=None, yaw_max_rad=None, loo=dict(none), direct=dict(none))
    refusals, warnings = judge(r)
    assert refusals == [] and warnings == [{"what": "marks_missing", "source": "survey"}]
    r["site_check"]["start"].update(ok=False, position_m=0.3)  # the map's start off the site record's: told as before
    assert whats(judge(r)[1]) == ["marks_missing", "site_check_not_ok"]
    r["site_check"]["start"].update(ok=True, position_m=0.01)
    # marks named in it: the check of a survey that has them, without its figures (Codex #1094 r1 P2)
    r["site_check"]["loo"]["marks"] = {"mark_1": {"position_m": 0.02, "yaw_rad": 0.01}}
    assert "report_unreadable" in whats(judge(r)[0])
    r["site_check"]["loo"]["marks"] = {}
    r["site_check"]["points"] = 3
    assert "report_unreadable" in whats(judge(r)[0])
    r["site_check"]["points"] = 0
    assert judge(r)[0] == []
    del r["site_check"]["direct"]["why"]
    assert "report_unreadable" in whats(judge(r)[0])
