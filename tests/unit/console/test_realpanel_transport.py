"""console/web/js/realpanel.js, PR-c2 console and records (transport plan PR-c, Ay-7, Cx-P2-4): the transport mode on
one line, the lifted / settled / withdrawn prompts naming the physical condition (lifted also the mode), the live
warning rows, the precondition scope and the session's final verdict."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js")

DRIVER = """
import * as P from "file://%s";
const st = (extra = {}) => ({t: "real_status", session_epoch: 3, permit: {state: "OFF"}, mission: {status: "idle"},
  bypassed: [], ...extra});
const req = (kind, mode) => st({transport_mode: mode, operator_request: {kind, serial: 4}});
const out = {};
out.mode = [P.modeLine(st({transport_mode: "full"})), P.modeLine(st({transport_mode: "s10"})), P.modeLine(st()),
            P.modeLine(null)];
out.req = [P.requestText(req("lifted", "full")), P.requestText(req("lifted", "s10")),
           P.requestText(req("settled", "full")), P.requestText(req("withdrawn", "full")),
           P.requestText(req("other", "full")), P.requestText(st())];
out.warn = P.runWarningRows(st({warnings: [
    {kind: "duration_capped", computed_s: 4000, applied_s: 3600},
    {kind: "run_time_short", remaining_s: 120.5, budget_s: 300},
    {kind: "withdraw_blocked"}, {kind: "loaded_stop_over_model"},
    {kind: "layer_inside_free_unconfirmed", states: ["loaded", "unloaded"]}],
  cap_zero: {check: "layer", direction: -1, reason: "occupied"}, record_close_pending: [7]}));
out.noWarn = P.runWarningRows(st());
out.unusable = P.runWarningRows(st({warnings: [{kind: "layer_inside_free_unconfirmed", states: ["loaded", "unloaded"],
                                                reasons: {loaded: "binding:boot_id", unloaded: "no_approval"}}]}));
out.scope = [P.scopeText(st({precondition_scope: {C5: "start_to_insert_corridor", C11: "test_pallet_mass_lift",
                                                  C13: "unloaded_braking"}})), P.scopeText(st())];
out.final = [P.finalText({t: "real_final", exit: 0, verdict: "done", reason: "mission_done"}),
             P.finalText({t: "real_final", exit: 3, verdict: "record_incomplete", reason: "mission_done"}),
             P.finalText({t: "real_final", exit: 1, verdict: "not_done", reason: "deadline"}), P.finalText(null)];
out.handoff = [P.finalText({t: "real_final", exit: 1, verdict: "not_done", reason: "signal", claim_released: true,
                            insert_record: {state: "closed", how: "withdrawn"}}),
               P.finalText({t: "real_final", exit: 1, verdict: "not_done", reason: "signal", claim_released: false,
                            insert_record: {state: "durable"}})];
const ended = (reason, released, state, more = {}) => P.finalText({t: "real_final", exit: 1, verdict: "not_done",
  reason: "signal", record_complete: true, claim_released: released, insert_record: {state},
  last_result: {outcome: "cancelled", reason}, inside_free_unapproved: ["loaded", "unloaded"], ...more});
const ONP = "real:exception:RealRequireFailed:obstacle_no_progress in return_home";
out.teleop = [ended(ONP, true, "closed"), ended(ONP, true, "durable"), ended(ONP, false, "closed"),
              ended("Tracking timeout in return_home", true, "closed"), ended("Tracking timeout in approach", true, "closed"),
              ended("real:exception:RealRequireFailed:obstacle_no_progress in approach", true, "closed"),
              ended(ONP, true, "closed", {inside_free_unapproved: ["loaded"]}),
              ended(ONP, true, "closed", {inside_free_unapproved: []}),
              ended(ONP, true, "closed", {record_complete: false, exit: 3, verdict: "record_incomplete"})];
out.slam = [P.finalText({t: "real_final", exit: 1, verdict: "not_done", reason: "source_fatal:slam_stale_timeout",
                         slam_end: {reason: "slam_stale_timeout", class: "link", line: "SLAM 연결 끊김 -- x"}}),
            P.finalText({t: "real_final", exit: 1, verdict: "not_done", reason: "signal", slam_end: null}),
            ended(ONP, true, "closed", {slam_end: {reason: "slam_link_lost:x", class: "link", line: "포크 상태 확인 -- y"}})];
out.slamWarn = P.runWarningRows({warnings: [{kind: "slam_hold_too_long", travel_m: 1.234, limit_m: 1.0},
  {kind: "seed_moved"}, {kind: "relocalize_moved"}, {kind: "slam_not_localized"}]}).map((r) => r.text);
console.log(JSON.stringify(out));
"""


def test_the_transport_texts(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    full, s10, none_, null_ = out["mode"]
    assert "전체 운반" in full and "운반 높이" in s10 and none_ == "" and null_ == ""
    lifted_full, lifted_s10, settled, withdrawn, other, no_req = out["req"]
    assert "바닥에서" in lifted_full and "전체 운반" in lifted_full  # the physical condition and the mode
    assert "운반 높이" in lifted_s10
    assert "바닥" in settled and "포크" in withdrawn
    assert other == "other" and no_req == ""
    kinds = [r["key"] for r in out["warn"]]
    assert kinds == ["duration_capped", "run_time_short", "withdraw_blocked", "loaded_stop_over_model",
                     "layer_inside_free_unconfirmed", "cap_zero", "record_close"]
    assert "loaded, unloaded" in out["warn"][4]["text"] and "귀환" in out["warn"][4]["text"]
    assert "원격조종" not in out["warn"][4]["text"]  # the start cannot tell the return's end (Codex round 5 P2)
    assert all(r["cls"] == "note" and r["text"] for r in out["warn"])
    assert "3600" in out["warn"][0]["text"] and "120" in out["warn"][1]["text"]
    assert out["noWarn"] == []
    (unusable,) = out["unusable"]  # an approval the board of now cannot use says why (Codex PR-c2 impl round 2 P2)
    assert "loaded" in unusable["text"] and "boot_id" in unusable["text"] and "no_approval" not in unusable["text"]
    scope, no_scope = out["scope"]
    assert "C5" in scope and "C11" in scope and "C13" in scope and no_scope == ""
    # Codex PR-c2 impl round 3 P1-3: a blocked withdraw is the field recovery's, never teleop's; the return's teleop
    # finish waits for the run's end showing the device released and this insert record closed
    blocked = out["warn"][2]["text"]
    assert "현장 복구" in blocked and "원격조종" not in blocked
    # Codex PR-c2 impl round 5 P2: teleop is offered only from the final verdict, when the return ended on the obstacle
    # handling and the run's end shows the device released and this insert record closed; a Tracking timeout in the
    # return is teleop only if its last ticks were obstacle holds (the record says), any other end is not teleop's
    onp, onp_open, onp_kept, timeout, other_timeout, onp_approach, one_ok, both_ok, no_record = out["teleop"]
    assert "원격조종" in onp and "현장 복구" not in onp
    assert "현장 복구" in onp_open and "원격조종으로" not in onp_open
    assert "현장 복구" in onp_kept and "원격조종으로" not in onp_kept
    assert "장애물 hold" in timeout and "현장 복구" in timeout
    assert "원격조종" not in other_timeout and "원격조종" not in onp_approach
    # round 6 P2: the rule is the day with no cargo state usable (plan row 4b); an approved run's blocked return and a
    # run whose record is incomplete are the field recovery's
    for text in (one_ok, both_ok, no_record):
        assert "원격조종으로" not in text and "현장 복구" in text, text
    assert "기록" in no_record and "보류" in no_record
    released, kept = out["handoff"]
    assert "장치 해제됨" in released and "삽입 기록 닫힘" in released
    assert "장치 해제 안 됨" in kept and "삽입 기록 열림" in kept
    ok, rec, not_done, nothing = out["final"]
    assert "0" in ok and "기록" in rec and "3" in rec and "deadline" in not_done and nothing == ""


def test_bundle1_the_slam_end_line_and_the_slam_warning_rows(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    shown, plain, over_return = out["slam"]
    # Codex impl round 1 P1-2: the SLAM end's line replaces an earlier mission's return handoff
    assert "포크 상태 확인 -- y" in over_return and "원격조종으로 귀환" not in over_return
    assert "slam_stale_timeout · SLAM 연결 끊김 -- x" in shown and "SLAM" not in plain
    hold, moved, stand, lost = out["slamWarn"]
    assert "1.23 m" in hold and "1.00 m" in hold
    assert "다시 선언" in moved and "다시 선언" in stand and "정지 확인" in stand
    assert "세션을 끝내고" in lost and "경고:" not in " ".join(out["slamWarn"])


def test_a_long_preparation_names_what_it_waits_on(tmp_path):
    """Mock day 2026-12-17: 900 s of ``preparing`` with no reason on the screen."""
    script = tmp_path / "p.mjs"
    script.write_text("""
import * as P from "file://%s";
const rows = (w) => P.runWarningRows({t: "real_status", warnings: [], prepare_wait: w}).map((r) => r.text);
console.log(JSON.stringify([rows(null), rows({on: "planning_grid", since_s: 12.4, dropped: 0}),
  rows({on: "plan", since_s: 31, dropped: 3})]));
""" % (ROOT / "console/web/js/realpanel.js"))
    none, grid, plan = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert none == []
    assert grid == ["출발 준비 중 12 s · 현재 위치 보정으로 만든 장애물 지도를 기다립니다"]
    assert plan == ["출발 준비 중 31 s · 경로 계산 중입니다. 끝나면 출발하고, 그때까지 차는 서 있습니다 · 위치 보정이 바뀌어 버린 계획 3건"]
