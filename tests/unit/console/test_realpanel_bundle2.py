"""console/web/js/realpanel.js, refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md 2.2, 4): the
start and placement warnings' Korean lines, the preconditions run on nominal values shown as warned (never as passed,
never as blocked), and the adopted case-A path drawn only while its mission is the active one."""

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
const out = {};
out.warn = P.runWarningRows(st({warnings: [
  {kind: "case_a_path", reasons: ["case_a:approach_outside_corridor"], max_off_m: 0.234, reverse_m: 0.0},
  {kind: "case_a_path", reasons: ["case_a:approach_outside_corridor", "case_a:approach_reverse"], max_off_m: 0.2,
   reverse_m: 0.45, reverse_after_m: 0.0},
  {kind: "case_a_placement", d_m: 0.12, yaw_deg: 1.25, pallet_id: "P-1"},
  {kind: "case_a_placement", d_m: 0.13, yaw_deg: 0.5, pallet_id: "P-2"},
  {kind: "start_off_tape", start_m: 0.153, start_deg: 2.0, where: "submit"},
  {kind: "start_off_mission", case: "C", start_m: 0.032, start_deg: 0.2, tol_m: 0.01, tol_deg: 0.5, where: "arm"},
  {kind: "not_at_plan_start", moved_m: 0.2},
  {kind: "precondition_unmeasured", precondition: "C12", file: "vehicle", key: "wheel_radius"},
  {kind: "precondition_unmeasured", precondition: "C5", file: "lidar", key: "mount"},
  {kind: "precondition_unmeasured", precondition: "C9", file: "record", key: "s10_speed",
   line: "precondition:C9:s10_speed:unset"},
  {kind: "precondition_unmeasured", precondition: "C5", file: "record", key: "scan_coverage",
   line: "precondition:C5:scan_coverage:map_id"}]}));
out.map = P.runWarningRows(st({warnings: [{kind: "slam_map_differs",
  detail: "slam_map_differs: the loaded map shows 0.938 of the survey's occupied cells"}]}));
out.later = P.runWarningRows(st({warnings: [{kind: "case_a_path", reasons: ["case_a:approach_reverse"], max_off_m: 0.05,
  reverse_m: 1.2, reverse_after_m: 0.72, starts_after_s: 5.0}]}));
out.play = P.runWarningRows(st({warnings: [{kind: "precondition_unmeasured", precondition: "C12", file: "vehicle",
    key: "steering_control.play_compensation", applied: {half_rad: 0.045, envelope_m: 0.0296}},
  {kind: "play_side_unknown", phase: "insert"}]}));
out.playRow = P.preconditionRows(st({preconditions: {passed: [], runtime: [], warned: [{precondition: "C12", file: "vehicle",
  key: "steering_control.play_compensation", applied: {half_rad: 0.045, envelope_m: 0.0296}}]}}));
out.rec = P.preconditionRows(st({preconditions: {passed: [], runtime: [],
  warned: [{precondition: "C14", file: "record", key: "jetson_load", line: "precondition:C14:jetson_load:unset"}]}}));
out.lift = [P.preconditionRows(st({preconditions: {passed: [], runtime: [],
  warned: [{precondition: "C11", file: "record", key: "lift", line: "precondition:C11:lift:test_pallet",
            tested_pallet: "P-A", pallet: "P-B"}]}})),
  P.runWarningRows(st({warnings: [{kind: "precondition_unmeasured", precondition: "C11", file: "record", key: "lift",
    line: "precondition:C11:lift:test_pallet", tested_pallet: "P-A", pallet: "P-B"}]}))];
out.pre = P.preconditionRows(st({preconditions: {passed: ["C1", "C2"], runtime: [],
  warned: [{precondition: "C5", file: "lidar", key: "mount"},
           {precondition: "C12", file: "vehicle", key: "wheel_counts.left"}]}}));
const view = {mission_id: "m2", poses: [[0, 0, 1], [1, 0, 1]], corridor: [[0, 0], [2, 0]], half_m: 0.1, breach: null};
out.view = [P.caseAViewFor(st({case_a_view: view}), "m2"), P.caseAViewFor(st({case_a_view: view}), "m3"),
            P.caseAViewFor(st({case_a_view: view}), undefined), P.caseAViewFor(st(), "m2"), P.caseAViewFor(null, "m2")];
console.log(JSON.stringify(out));
"""


def test_the_bundle2_texts(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    play = [r["text"] for r in out["play"]]  # the steering play's compensation: said, the run goes on
    assert play[0].endswith("바퀴 유격 보상 미측정 — 임시 값 0.045 rad 사용 · 장애물 여유 3 cm 로 넓힘")
    assert "유격 보상 없이 계속 들어갑니다" in play[1]
    assert out["playRow"][0]["text"] == "경고 — C12 바퀴 유격 보상 미측정 — 임시 값 0.045 rad 사용 · 장애물 여유 3 cm 로 넓힘"
    assert out["map"][0]["text"] == "불러온 지도에 저장한 지도의 벽이 93.8 % 보임 · 계속 진행"
    w = out["warn"]
    assert [r["key"] for r in w] == ["case_a_path", "case_a_path", "case_a_placement:P-1", "case_a_placement:P-2",
                                     "start_off_tape", "start_off_mission", "not_at_plan_start",
                                     "precondition_unmeasured:vehicle:wheel_radius",
                                     "precondition_unmeasured:lidar:mount", "precondition_unmeasured:record:s10_speed",
                                     "precondition_unmeasured:record:scan_coverage"]
    assert all(not r["text"].startswith("경고: ") for r in w)  # every kind has its own line
    assert "승인 통로 밖" in w[0]["text"] and "23 cm" in w[0]["text"] and "후진" not in w[0]["text"]
    assert "승인 통로 밖" in w[1]["text"] and "먼저 0.45 m 후진" in w[1]["text"]  # both reasons, split
    assert "0.72 m 앞으로 간 뒤 1.20 m 후진" in out["later"][0]["text"]
    assert "화면에 나온 지 5초 뒤 출발" in out["later"][0]["text"] and "출발" not in w[0]["text"]
    assert "12 cm" in w[2]["text"] and "1.3°" in w[2]["text"]
    assert "15 cm" in w[4]["text"] and "다시 제출" in w[6]["text"]
    assert w[5]["text"].startswith("C 출발 자세") and "3.2 cm" in w[5]["text"] and "허용 1 cm" in w[5]["text"]
    assert "계속 진행" in w[5]["text"]
    assert "바퀴 반지름" in w[7]["text"] and "공칭값" in w[7]["text"] and "LiDAR 장착" in w[8]["text"]
    # hardware-day review item 1: a warned record item says which and why, never "nominal value"
    assert "S10 속도 승인 기록 없음" in w[9]["text"] and "공칭값" not in w[9]["text"]
    assert "스캔 덮음 어긋남: map_id" in w[10]["text"]
    (rec,) = out["rec"]
    assert rec["cls"] == "warn" and "C14 Jetson 부하 기록 없음" in rec["text"] and "공칭값" not in rec["text"]
    pre = out["pre"]
    assert pre[0]["cls"] == "pass" and "C1 · C2" in pre[0]["text"]
    warned = [r for r in pre if r["key"].startswith("warned:")]
    assert [r["cls"] for r in warned] == ["warn", "warn"] and all("공칭값" in r["text"] for r in warned)
    assert "막힘" not in json.dumps(pre, ensure_ascii=False)
    shown, other, no_mission, none_, null_ = out["view"]
    assert shown["mission_id"] == "m2" and other is None and no_mission is None and none_ is None and null_ is None


MAPVIEW = """
import { contentBounds } from "file://%s";
const view = {mission_id: "m2", poses: [[0, 0, 1], [-3, 0, -1], [-3, 2, 1]], corridor: [[0, 0], [5, 0]], half_m: 0.1};
const targets = {pallets: [{pose: {x_m: 5, y_m: 0}}], destinations: []};
console.log(JSON.stringify([contentBounds(null, targets, null), contentBounds(null, targets, null, view),
                            contentBounds(null, targets, null, null)]));
"""


def test_the_map_fit_holds_the_adopted_path(tmp_path):
    """Codex impl r2 P2-1: an operating console with no grid and no tick state -- the fit takes in the adopted path's
    reverse piece behind the start, not only the pallet."""
    script = tmp_path / "m.mjs"
    script.write_text(MAPVIEW % (ROOT / "console/web/js/mapview.js"))
    plain, with_view, none = json.loads(
        subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert plain == none and plain["x0"] == pytest.approx(4.0)
    assert with_view["x0"] <= -3.5 and with_view["x0"] + with_view["w"] >= 6.0 and with_view["y0"] + with_view["h"] >= 2.5


def test_the_lift_test_on_another_pallet_reads_as_a_warning_naming_both(tmp_path):
    """User decision 2026-12-12: a C11 record taken on another pallet is warned with both pallets named."""
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    pre, warn = out["lift"]
    (row,) = [r for r in pre if r["key"] == "warned:record:lift"]
    assert row["cls"] == "warn" and "다른 팔레트" in row["text"] and "P-A" in row["text"] and "P-B" in row["text"]
    (w,) = warn
    assert "다른 팔레트" in w["text"] and "P-A" in w["text"] and "P-B" in w["text"]


def test_the_attended_tries_warnings_say_what_was_not_measured(tmp_path):
    """lead 2026-12-22 (``--attended``): each says what is missing and what the person watches in its place."""
    D = "lead-2026-12-22-attended"
    w = [{"precondition": c, "file": f, "key": k, "attended": D, "line": f"precondition:{c}:{k}:unset", **x} for c, f, k, x in (
        ("C2", "record", "s5_safety", {"stop_check": {"console_stop": {"distance_m": 0.034, "speed_mps": 0.13},
                                                      "command_loss": {"distance_m": 0.041}, "power_cut": {"distance_m": None}}}),
        ("C2", "record", "iwdg_evidence", {}), ("C3", "record", "fault_detection", {}), ("C11", "record", "lift", {}),
        ("C13", "record", "stop_model", {}), ("C13", "layer", "permission.stop_model.latency_s", {}),
        ("C13", "layer", "permission.stop_model.decel_mps2", {}), ("C5", "lidar", "first_beam_err_s", {}))]
    script = tmp_path / "a.mjs"
    script.write_text(f'''import * as P from "file://{ROOT / "console/web/js/realpanel.js"}";
console.log(JSON.stringify(P.preconditionRows({{preconditions: {{passed: [], runtime: [], warned: {json.dumps(w)}}}}})));''')
    rows = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    text = [r["text"] for r in rows]
    assert len(text) == 8 and all(t.startswith("경고 — C") for t in text)
    assert not any("undefined" in t or "공칭값" in t or "_" in t for t in text), text
    assert "3.4 cm" in text[0] and "4.1 cm" in text[0]
    assert "첫 승강" in text[3] and "포크" in text[3]


def test_a_stop_check_not_whole_says_what_is_there_and_asks_for_one_press(tmp_path):
    """lead 2026-12-24: none, old or with a stop not made: the run starts and the line says so."""
    rows = [{"precondition": "C2", "file": "record", "key": "s5_safety", "attended": "lead-2026-12-22-attended", "line": "x",
             "stop_check_why": why, "stop_check": {"console_stop": None, "command_loss": made, "power_cut": None}}
            for why, made in (("missing", None), ("incomplete", {"distance_m": 0.041}), ("unreadable", None))]
    script = tmp_path / "s.mjs"
    script.write_text(f'''import * as P from "file://{ROOT / "console/web/js/realpanel.js"}";
console.log(JSON.stringify({json.dumps(rows)}.map((w) => P.preconditionRows({{preconditions: {{passed: [], runtime: [], warned: [w]}}}})[0].text)));''')
    none, part, unread = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert "정지 확인 없음 ·" in none and "STOP" in none
    assert "일부만 있음(명령 끊김 4.1 cm)" in part and "undefined" not in part
    assert "읽지 못함" in unread


def test_a_lowering_that_ended_early_says_how_far_is_left_and_asks_once_more(tmp_path):
    """lead 2026-12-23 (HIL 1166799): the count had 13 cm left when the settled question came."""
    def st(kind="settled", h=0.1327, **req):
        return {"operator_request": {"kind": kind, "serial": 2, **req}, "lift_estimate": None if h is None else {"height_m": h}}

    cases = [st(), st(h=0.02), st(h=0.0), st(h=None), st("withdrawn"), st(h=0.15, drop_surface_m=0.13)]
    script = tmp_path / "s.mjs"
    script.write_text(f'''import * as P from "file://{ROOT / "console/web/js/realpanel.js"}";
console.log(JSON.stringify({json.dumps(cases)}.map((s) => [P.requestText(s), P.askAgainText(s)])));''')
    got = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert [("추정" in t, a is not None) for t, a in got] == [
        (True, True), (True, False), (False, False), (False, False), (False, False), (True, False)], got
    assert "추정 13 cm 남음" in got[0][0] and "13 cm" in got[0][1] and "추정 2 cm 남음" in got[5][0]
