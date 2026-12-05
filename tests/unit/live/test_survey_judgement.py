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
           "fit": {"sha256": FIT, "ok": True, "transform": [0.01, 0.0, 0.0], "origin_rear": [0.0, 0.0, 0.0],
                   "limits": {"position_m": 0.10, "yaw_rad": 0.0873}},
           "site_check": {"map_id": MAP, "fit_sha256": FIT, "problems": [], "position_max_m": 0.02,
                          "yaw_max_rad": 0.01, "limits": {"position_m": 0.10, "yaw_rad": 0.0524},
                          "loo": {"ok": True}, "direct": {"ok": True},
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
    lambda e: e.update(verdict="fail", reasons=["not_an_erase_reason"]),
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
