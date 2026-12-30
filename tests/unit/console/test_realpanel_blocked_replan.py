"""console/web/js/realpanel.js, 8.1 follow-up (docs/plans/2026-12-07-real-blocked-replan.md D5-D6): the blocked
replan's warnings -- its latest ask or answer, the spent budget and an occupied goal -- each state what the run does
now and what is left to do when the obstacle cannot be cleared (map placement D7: the run no longer ends by its time)."""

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
const st = (warnings, counts = {}, mid = 2) => ({t: "real_status", warnings, warning_counts: counts,
  mission: {status: "running", mission_id: mid}});
const out = {};
out.asked = P.runWarningRows(st([
  {kind: "obstacle_replan", mission_id: 2, phase: "return_home", stage: "asked", count: 1, leg: 2},
  {kind: "obstacle_replan", mission_id: 2, phase: "return_home", stage: "answered", count: 1, status: "no_path",
   installed: false},
  {kind: "obstacle_replan", mission_id: 2, phase: "return_home", stage: "asked", count: 2, leg: 2}],
  {obstacle_replan: 3}));
out.installed = P.runWarningRows(st([
  {kind: "obstacle_replan", mission_id: 2, phase: "transport", stage: "answered", count: 1, status: "success",
   installed: true, length_m: 3.24}]));
out.closed = P.runWarningRows(st([
  {kind: "obstacle_replan", mission_id: 2, phase: "return_home", stage: "answered", count: 2, status: "same_path",
   installed: false}]));
out.spentReturn = P.runWarningRows(st([
  {kind: "obstacle_replans_spent", mission_id: 2, phase: "return_home", used: 5, last_status: "no_path"}]));
out.spentTransport = P.runWarningRows(st([
  {kind: "obstacle_replans_spent", mission_id: 2, phase: "transport", used: 5, last_status: "timeout"}]));
out.goalReturn = P.runWarningRows(st([
  {kind: "obstacle_at_goal", mission_id: 2, phase: "return_home", remaining_m: 0.31}]));
out.goalTransport = P.runWarningRows(st([
  {kind: "obstacle_at_goal", mission_id: 2, phase: "transport", remaining_m: 0.2}]));
const answered = {kind: "obstacle_replan", mission_id: 2, phase: "return_home", stage: "answered", count: 2,
  status: "invalid_start", installed: false};
const room = {backoff_status: "unmet:no_advice", backoff_limit_m: 1.2, backoff_need_m: null, cell_xy: [2.83, 0.97]};
out.behind = P.runWarningRows(st([{...answered, ...room, backoff_blocked: "behind", backoff_blocked_at_m: 0.35}]));
out.near = P.runWarningRows(st([{...answered, ...room, backoff_blocked: "near", backoff_blocked_at_m: 1.2}]));
out.touching = P.runWarningRows(st([{...answered, ...room, backoff_blocked: "here", backoff_blocked_at_m: 0}]));
out.noWay = P.runWarningRows(st([{...answered, status: "no_path", backoff_status: "unmet:search_no_path",
  backoff_limit_m: 1.2, backoff_need_m: 0.59, backoff_tried_m: 0.62}]));
out.clipped = P.runWarningRows(st([{...answered, backoff_status: "unmet:clipped", backoff_limit_m: 1.2,
  backoff_need_m: 1.2}]));
out.spentOther = P.runWarningRows(st([
  {kind: "obstacle_replans_spent", mission_id: 1, phase: "return_home", used: 5, last_status: "no_path", ...room}]));
out.spentWhy = P.runWarningRows(st([
  {kind: "obstacle_replans_spent", mission_id: 2, phase: "return_home", used: 5, last_status: "invalid_start", ...room}]));
out.byPallet = P.runWarningRows(st([{...answered, status: "no_path", ...room, blocking_pallets: ["P2", "S1"]}]));
out.pastPallet = P.runWarningRows(st([{kind: "other_pallet_close", pallets: ["P2"]}]));
out.wait = P.runWarningRows({...st([]), plan_wait: {phase: "return_home", since_s: 23.4, detour: true, limit_s: 60}});
out.waitPlan = P.runWarningRows({...st([]), plan_wait: {phase: "transport", since_s: 7.2, detour: false, limit_s: null}});
out.blocked = P.runWarningRows({...st([]), blocked_wait: {phase: "approach", since_s: 22.4, limit_s: 60}});
out.blockedHome = P.runWarningRows({...st([]), blocked_wait: {phase: "return_home", since_s: 90.2, limit_s: null, tries: 6}});
out.boardLate = P.runWarningRows(st([{kind: "board_let_go", mission_id: 2, phase: "transport", why: "board_late"}]));
out.unseen = P.runWarningRows({...st([]), blocked_wait: {phase: "return_home", since_s: 90.2, limit_s: null, tries: 6,
  why: "unknown", side: "front_left"}});
out.unseenBehind = P.runWarningRows({...st([]), blocked_wait: {phase: "approach", since_s: 12, limit_s: null, why: "unknown", side: "rear"}});
out.unseenSomewhere = P.runWarningRows({...st([]), blocked_wait: {phase: "approach", since_s: 12, limit_s: null, why: "unknown"}});
out.blockedRight = P.runWarningRows({...st([]), blocked_wait: {phase: "approach", since_s: 12, limit_s: null, why: "occupied", side: "front_right"}});
out.covered = P.runWarningRows({...st([]), covered_wait: {phase: "approach", since_s: 75.2, sectors: [8, 9]}});
out.slam = P.runWarningRows({...st([]), slam_wait: {since_s: 2.4, limit_s: 5}});
out.liveDrop = P.runWarningRows({...st([]), live_search: {phase: "transport", failed: 1, since_s: 212.4}});
out.liveHome = P.runWarningRows({...st([]), live_search: {phase: "return_home", failed: 2, since_s: 40.2}});
out.map = P.runWarningRows({...st([]), layer_wait: {since_s: 3.2, limit_s: 10, scans: true},
  slow_hold: {since_s: 2.2, limit_s: 10, in_window: 1}});
out.mapNoScan = P.runWarningRows({...st([]), layer_wait: {since_s: 3.2, limit_s: 10, scans: false}});
out.slow = P.runWarningRows({...st([{kind: "loop_slow", mission_id: 2, count: 3, window_s: 60, phase: "transport"}]),
  slow_hold: {since_s: 0.6, limit_s: 10, in_window: 3}});
out.otherMission = P.runWarningRows(st([
  {kind: "obstacle_replan", mission_id: 1, phase: "return_home", stage: "asked", count: 1}], {}, 3));
console.log(JSON.stringify(out));
"""


def run(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    return json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)


def texts(rows):
    return " ".join(r["text"] for r in rows)


def test_the_replan_shows_its_latest_row_with_the_count(tmp_path):
    rows = run(tmp_path)["asked"]
    assert [r["key"] for r in rows] == ["obstacle_replan"]
    assert "2번째" in rows[0]["text"] and "귀환" in rows[0]["text"]


def test_an_answer_says_whether_the_path_changed(tmp_path):
    out = run(tmp_path)
    assert "3.2 m" in texts(out["installed"]) and "운반" in texts(out["installed"])
    assert "같은 경로" in texts(out["closed"]) and "기다" in texts(out["closed"])


def test_the_spent_budget_states_what_the_end_offers_per_phase(tmp_path):
    out = run(tmp_path)
    assert "5번" in texts(out["spentReturn"]) and "원격조종" in texts(out["spentReturn"])
    assert "현장 복구" in texts(out["spentTransport"]) and "원격조종" not in texts(out["spentTransport"])


def test_an_occupied_goal_is_warned_with_the_same_end(tmp_path):
    out = run(tmp_path)
    assert "목표" in texts(out["goalReturn"]) and "원격조종" in texts(out["goalReturn"])
    assert "현장 복구" in texts(out["goalTransport"])


def test_no_row_tells_the_operator_to_stop_the_run(tmp_path):
    out = run(tmp_path)
    for name in ("asked", "installed", "closed", "spentReturn", "spentTransport", "goalReturn", "goalTransport"):
        text = texts(out[name])
        assert "중지하" not in text and "멈추세요" not in text and "종료하세요" not in text, name


def test_an_earlier_missions_replan_is_not_shown_as_this_ones(tmp_path):
    assert run(tmp_path)["otherMission"] == []


def test_a_failed_backoff_says_how_far_back_and_which_cell(tmp_path):
    out = run(tmp_path)
    for name in ("behind", "near", "spentWhy"):
        assert "뒤로 1.20 m 안에 빠질 자리가 없습니다" in texts(out[name])
        assert "막는 칸 (2.83, 0.97)" in texts(out[name]), name
    assert "뒤로 0.35 m 에서 막힘" in texts(out["behind"]) and "에서 막힘" not in texts(out["near"])
    assert "선 자리에서 이미 닿아 있음" in texts(out["touching"])
    assert "뒤로 0.62 m 물러선 자리에서" in texts(out["noWay"]) and "(경로 없음)" in texts(out["noWay"])
    assert "여유가 모자랍니다" in texts(out["clipped"]) and "찾지 못했습니다" not in texts(out["clipped"])
    assert out["spentOther"] == []
    assert "null" not in json.dumps(out, ensure_ascii=False) and "NaN" not in json.dumps(out, ensure_ascii=False)


def test_the_pallets_in_the_way_are_named(tmp_path):
    """docs/plans/2026-12-17-other-pallets-as-obstacles.md."""
    out = run(tmp_path)
    assert "다른 팔레트 P2, S1 가 길을 막습니다" in texts(out["byPallet"]) and "막는 칸" not in texts(out["byPallet"])
    assert "다른 팔레트 P2 가까이 지나는 경로입니다 · 계속 진행" in texts(out["pastPallet"])


def test_a_standing_search_shows_what_it_does_and_how_long(tmp_path):
    out = run(tmp_path)
    assert texts(out["wait"]) == "귀환 우회 경로를 찾는 중 23 s / 최대 60 s · 그동안 차는 서 있습니다"
    assert texts(out["waitPlan"]) == "운반 경로를 계산하는 중 7 s · 그동안 차는 서 있습니다"


def test_the_wait_before_a_blocked_way_is_counted_to_its_end(tmp_path):
    (row,) = run(tmp_path)["blocked"]
    assert "가는 길이 막혀 기다리는 중 22 s / 60 s" in row["text"] and "팔레트 접근" in row["text"]


def test_the_wait_before_unseen_ground_says_which_side_it_is(tmp_path):
    """Lead 2026-12-30: two mock runs stood 25 minutes before cells nobody had seen; the page has to say where."""
    out = run(tmp_path)
    said = {k: out[k][0]["text"] for k in ("unseen", "unseenBehind", "unseenSomewhere", "blockedRight")}
    assert said["unseen"] == "귀환 · 라이다에 왼쪽 앞이 안 보여 기다리는 중 90 s · 보이면 이어서 갑니다"
    assert "라이다에 뒤가 안 보여" in said["unseenBehind"] and "라이다에 가는 길이 안 보여" in said["unseenSomewhere"]
    assert "오른쪽 앞이 막혀 기다리는 중 12 s · 치우면 이어서 갑니다" in said["blockedRight"]


def test_a_board_late_once_is_told_as_that(tmp_path):
    (row,) = run(tmp_path)["boardLate"]
    assert "보드가 잠깐 늦어 섰습니다" in row["text"] and "이어서 갑니다" in row["text"]


def test_a_wait_for_the_position_says_how_long_and_that_the_truck_stands(tmp_path):
    rows = run(tmp_path)["slam"]
    assert [r["key"] for r in rows] == ["slam_wait"]
    assert rows[0]["text"] == "위치 계산을 기다리는 중 2 s / 5 s · 그동안 차는 서 있습니다"


def test_a_wait_for_the_obstacle_map_is_one_line_and_tells_a_silent_lidar_apart(tmp_path):
    got = run(tmp_path)
    assert [r["text"] for r in got["map"]] == ["장애물 지도 계산을 기다리는 중 3 s / 10 s · 그동안 차는 서 있습니다"]
    assert [r["text"] for r in got["mapNoScan"]] == ["라이다 스캔을 기다리는 중 3 s / 10 s · 그동안 차는 서 있습니다"]


def test_a_slow_program_says_the_truck_stands_and_how_often(tmp_path):
    rows = run(tmp_path)["slow"]
    text = " ".join(r["text"] for r in rows)
    assert "slow_hold" in [r["key"] for r in rows] and "1 s / 10 s" in text and "60초에 3번" in text


def test_after_a_failed_live_plan_the_search_for_the_drop_is_told_with_its_time(tmp_path):
    """Mock day 30125: five live transport plans of some 200 s each, the page silent; display only."""
    got = run(tmp_path)
    assert [r["text"] for r in got["liveDrop"]] == ["내려놓을 자리로 가는 길을 찾는 중 · 212초째 · 차는 서 있습니다 · 오래 걸리면 작업을 멈추고 내려놓을 자리를 벽에서 띄워 다시 놓으세요"]
    assert [r["text"] for r in got["liveHome"]] == ["출발 자리로 돌아가는 길을 찾는 중 · 40초째 · 차는 서 있습니다"]


def test_a_covered_lidar_asks_for_a_look_and_says_the_truck_goes_on(tmp_path):
    rows = run(tmp_path)["covered"]
    assert [r["key"] for r in rows] == ["covered_wait"] and rows[0]["cls"] == "warn"
    assert "라이다 앞이 가려졌는지 봐 주세요" in rows[0]["text"] and "75 s" in rows[0]["text"]
    assert "스스로 이어서" in rows[0]["text"]
