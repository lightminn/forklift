"""console/web/js/realpanel.js (5c-1b, real safety wiring design 5.1): the real operator panel's decisions."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
DRIVER = """
import * as P from "file://%s";
const st = (permit, mission, extra = {}) => ({t: "real_status", session_epoch: 3, permit: {state: permit},
  mission: {status: mission}, bypassed: [], ...extra});
const out = {};
out.shown = [P.panelShown({t: "real_status"}), P.panelShown({t: "state"}), P.panelShown(null)];
const reg = {session_epoch: 3, revision: 5};
out.rev = [P.submitRevision(reg, st("OFF", "idle", {targets_revision: 5})),
           P.submitRevision(reg, st("OFF", "idle", {targets_revision: 6})),
           P.submitRevision(reg, {...st("OFF", "idle", {targets_revision: 5}), session_epoch: 4}),
           P.submitRevision(null, st("OFF", "idle", {targets_revision: 5})),
           P.submitRevision(reg, st("OFF", "idle", {targets_revision: 5}), {targets_revision: 6})];
out.why = [P.closedWhy(st("OFF", "idle"), true), P.closedWhy(st("DRIVING", "running"), true),
           P.closedWhy(st("LATCHED", "running"), true), P.closedWhy(st("OFF", "idle"), false), P.closedWhy(null, true)];
out.submitWhy = [P.submitClosedWhy(st("OFF", "idle"), true, false), P.submitClosedWhy(st("LATCHED", "idle"), true, false),
                 P.submitClosedWhy(st("OFF", "idle", {mode: "STOPPED"}), true, false),
                 P.submitClosedWhy(st("OFF", "idle"), true, true),
                 P.submitClosedWhy(st("OFF", "idle", {restart_required: "RuntimeError:x"}), true, false)];
const gens = {session_epoch: 3, lease_id: "L1"};
out.mine = [P.statusIsMine(st("OFF", "idle", {lease: {holder: "me"}}), gens, "me"),
            P.statusIsMine(st("OFF", "idle", {lease: {holder: "other"}}), gens, "me"),
            P.statusIsMine({...st("OFF", "idle", {lease: {holder: "me"}}), session_epoch: 2}, gens, "me"),
            P.statusIsMine(st("OFF", "idle", {lease: {holder: "me"}}), {session_epoch: 3, lease_id: null}, "me")];
out.shownToggle = [P.toggleShown({check: "imu", on: true}, st("OFF", "idle", {bypassed: ["imu"]})),
                   P.toggleShown({check: "imu", on: false}, st("OFF", "idle", {bypassed: ["imu"]})),
                   P.toggleShown({check: "imu", on: false}, st("OFF", "idle"))];
const b = P.bypassButtons(st("OFF", "idle", {bypassed: ["imu"]}), true);
out.buttons = b.map((x) => [x.check, x.bypassed, x.enabled]);
out.closed = P.bypassButtons(st("READY", "running"), true).every((x) => !x.enabled && x.why);
const s7 = st("LATCHED", "running", {operator_request: {kind: "lifted", serial: 7, phase: "lift"}});
const key = P.answerKey(s7);
out.key = key;
out.open = [P.answerStillOpen(key, s7),
            P.answerStillOpen(key, st("LATCHED", "running", {operator_request: {kind: "lifted", serial: 8}})),
            P.answerStillOpen(key, {...s7, session_epoch: 4}),
            P.answerStillOpen(key, st("LATCHED", "running")), P.answerStillOpen(null, s7)];
const sA = st("OFF", "idle", {lease: {holder: "me"}});
out.sig = [P.statusSig({...sA, control_gen: 4}) === P.statusSig({...sA, control_gen: 4, permit: {state: "OFF", reason: "x"}}),
           P.statusSig({...sA, control_gen: 4}) === P.statusSig({...sA, control_gen: 5}),  // a second STOP: another
           P.statusSig(sA) === P.statusSig(st("OFF", "idle", {lease: {holder: "me"}, operator_request: {kind: "lifted", serial: 2}}))];
out.pose = [P.poseOf("3", "0.5", "90"), P.poseOf("x", 0, 0), P.poseOf(1, 2, Infinity)];
// 5c-2 (design 6, 8-9)
const rs = st("OFF", "idle", {relocalize_generation: 2, standing: true,
  relocalize: {generation: 2, attempt: 3, kind: "confirm", state: "refused", reason: "not_at_start",
               start_pose_m: 0.153, start_pose_deg: 1.2}});
out.rview = P.relocalizeView(rs);
out.rwhy = [P.relocalizeClosedWhy(rs, true), P.relocalizeClosedWhy({...rs, standing: false}, true),
            P.relocalizeClosedWhy({...rs, relocalize_generation: null}, true),
            P.relocalizeClosedWhy(st("READY", "running", {relocalize_generation: 2, standing: true}), true),
            P.relocalizeClosedWhy(rs, false)];
const ack = {session_epoch: 3, generation: 2, attempt: 3};
out.rresult = [P.relocalizeResult(ack, rs), P.relocalizeResult({...ack, attempt: 2}, rs),
               P.relocalizeResult(ack,
                 {...rs, relocalize_generation: null, relocalize: {...rs.relocalize, state: "confirmed", reason: null}}),
               P.relocalizeResult({...ack, session_epoch: 2}, rs),  // another session's ack
               P.relocalizeResult(ack, {...rs, relocalize_generation: 3})];  // a newer generation open
out.rgapNew = P.relocalizeView({...rs, relocalize_generation: 3}).gap;
out.rsig = P.statusSig(rs) === P.statusSig({...rs, relocalize_generation: 3});
// PR 7 design 6.1, 2: the manual-only notice reads the latch and the bypass, not the SLAM state
const latch = {reason: "not_localized", session_epoch: 3};
out.manual = [P.manualOnlyNotice(st("OFF", "idle")), P.manualOnlyNotice(st("OFF", "idle", {manual_only: latch,
              manual_only_blocking: true})), P.manualOnlyNotice(st("OFF", "idle", {manual_only: latch,
              manual_only_blocking: false, bypassed: ["slam"]})), P.manualOnlyNotice(null)];
// plan 2026-12-10 D4: the clock-rate line (strict links only; a held ARM shows its seconds; out of range is a stop)
const rate = (r) => st("OFF", "idle", {rate: r});
out.clock = [P.clockRateNotice(rate({strict: true, verdict: "unverified", progress_s: [4.2, 25.0]})),
             P.clockRateNotice(rate({strict: true, verdict: "unverified", progress_s: [9, 25], holding_arm_s: 7.4,
                                     hold_limit_s: 90})),
             P.clockRateNotice(rate({strict: true, verdict: "out_of_range"})),
             P.clockRateNotice(rate({strict: true, verdict: "verified"})),
             P.clockRateNotice(rate({strict: false, verdict: "unverified"})), P.clockRateNotice(rate(null))];
console.log(JSON.stringify(out));
"""

pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js")


def test_the_panel_decisions(tmp_path):
    script = tmp_path / "drive.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js").as_posix())
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert out["shown"] == [True, False, False]
    c = out["clock"]
    assert "보드 시계 확인 중 · 4 s" in c[0]["text"] and not c[0]["warn"]
    assert "7 s" in c[1]["text"] and "자동으로 출발" in c[1]["text"] and "최대 90 s" in c[1]["text"]
    assert c[2]["warn"] and "멈췄습니다" in c[2]["text"]
    assert c[3:] == [None, None, None]
    assert out["rev"] == [5, None, None, None, None]  # a newer list (either message) or another session: again
    assert out["submitWhy"][0] is None and all(isinstance(w, str) for w in out["submitWhy"][1:])
    assert "다시 시작" in out["submitWhy"][4]  # 6a: a failed mission collection asks for a restart
    assert out["mine"] == [True, False, False, False]
    assert out["shownToggle"] == [True, False, True]
    assert out["why"][0] is None and all(isinstance(w, str) for w in out["why"][1:])
    assert ["imu", True, True] in out["buttons"] and ["slam", False, True] in out["buttons"]
    assert len(out["buttons"]) == 12 and out["closed"] is True  # start_pose: 5c-2, d5_pocket: 5d, f1: 7c-2b
    assert out["key"] == {"session_epoch": 3, "kind": "lifted", "serial": 7}
    assert out["open"] == [True, False, False, False, False]
    assert out["pose"][0][:2] == [3, 0.5] and abs(out["pose"][0][2] - 1.5707963) < 1e-6
    assert out["pose"][1] is None and out["pose"][2] is None
    assert out["sig"] == [True, False, False]
    assert out["rview"]["open"] and out["rview"]["generation"] == 2 and out["rview"]["gap"] == "15.3 cm · 1.2°"
    assert out["manual"][0] == "" and out["manual"][3] == ""
    assert out["manual"][1].startswith("위치 추정 실패 — 자율은 세션을 다시 시작해야 함")
    assert out["manual"][2] == "우회 중: slam(not_localized)"
    assert out["rwhy"][0] is None and all(isinstance(w, str) for w in out["rwhy"][1:])
    assert out["rresult"] == [{"state": "refused", "reason": "not_at_start"}, None,
                              {"state": "confirmed", "reason": None}, None, None]  # told after the close only
    assert out["rgapNew"] == ""  # generation 2's gap not under generation 3
    assert out["rsig"] is False  # a press drawn for generation 2 is not taken for 3


def test_the_panels_bypass_list_is_the_vehicles():
    """The console's list (realpanel.js BYPASSABLE) and the loop's (real_loop.BYPASSABLE) stay the same set."""
    import re

    from forklift_core.live.real_loop import BYPASSABLE

    text = (ROOT / "console/web/js/realpanel.js").read_text()
    js = re.search(r"export const BYPASSABLE = \[(.*?)\];", text, re.S).group(1)
    assert set(re.findall(r'"([a-z0-9_]+)"', js)) == set(BYPASSABLE)  # d5_pocket has a digit


U3C_DRIVER = """
import * as P from "file://%s";
const base = {t: "real_status", session_epoch: 3, permit: {state: "OFF"}, mission: {status: "idle"}, bypassed: [],
  targets_revision: 5};
const pre = {passed: ["C1", "C2"], load: {lift_target_m: 0.204, test_pallet: "P-S10", pallet_mass_kg: 4.56},
  runtime: [{id: "C7", item: "imu", state: "bypassed", why: "imu:unqualified"},
            {id: "C8", item: "d5_pocket", state: "blocked", why: "d5_pocket:no_depth_source"},
            {id: "C8", item: "pallet_confirm", state: "pass", why: null},
            {id: "C5", item: "scan", state: "note", why: "frame:stale"},
            {id: "C5", item: "scan", state: "note", why: null},
            {id: "C9", item: "odd", state: "weird", why: null}]};
const out = {};
out.rows = P.preconditionRows({...base, preconditions: pre}, (r) => `<${r}>`);
out.noRows = [P.preconditionRows(base), P.preconditionRows(null), P.preconditionRows({...base, preconditions: null})];
// bundle 5a: an open sparse or empty scan episode, per sensor, as a warning row (HIL included: no preconditions needed)
out.sparse = P.scanSparseRows({...base, scan: {sparse: {
  lidar: {since_s: 3.0, reason: "sparse", fraction: 0.184, usable_fraction: 0.2, min_fraction: 0.121},
  rear: {since_s: 4.0, reason: "empty_scan", fraction: 0.0, usable_fraction: 0.0, min_fraction: 0.0}}}});
out.noSparse = [P.scanSparseRows(base), P.scanSparseRows(null), P.scanSparseRows({...base, scan: {sparse: {}}}),
                P.scanSparseRows({...base, scan: {last_refusal: null}})];
// bundle 5b: the no-return policy's start warnings, a sensor whose frames cannot mark a no-return, closed sectors
const nrPolicy = {clear_m: 1.5, mount_measured: false, sector_deg: 20, sector_base_deg: -180, ring_off_deg: 40};
out.noReturn = P.scanNoReturnRows({...base, scan: {no_return: {policy: nrPolicy, sensors: {
  lidar: {mode: "nr1", closed: [0, 9]}, rear: {mode: "nan0", closed: []}}}}});
out.noReturnQuiet = [P.scanNoReturnRows(base), P.scanNoReturnRows(null),
  P.scanNoReturnRows({...base, scan: {no_return: {policy: {...nrPolicy, mount_measured: true, ring_off_deg: 0},
                                                   sensors: {lidar: {mode: "nr1", closed: []}}}}}),
  P.scanNoReturnRows({...base, scan: {no_return: null}})];
const d5 = {...base, register_serial: 2, still_serial: 7, preconditions: pre};
out.texts = P.palletConfirmTexts(d5);
out.noTexts = [P.palletConfirmTexts(base), P.palletConfirmTexts(null)];
out.textsNoLoad = P.palletConfirmTexts({...d5, preconditions: {...pre, load: null}});
const reg = {session_epoch: 3, revision: 5, pallet: "P-S10", pose: [1, 2, 0], serial: 2};
out.fields = [P.startFields(reg, d5), P.startFields(reg, base), P.startFields(null, base),
              P.startFields({...reg, serial: 1}, d5), P.startFields({...reg, revision: 4}, d5),
              P.startFields({...reg, session_epoch: 2}, d5), P.startFields(null, d5),
              P.startFields({...reg, serial: null}, d5), P.startFields(reg, null),
              P.startFields(reg, {...d5, still_serial: null})];  // not still: nothing to confirm
out.state = [P.startStateText({...d5, operator_start: true, operator_start_binding:
               {pallet_id: "P-S10", register_serial: 2, region: [1, 2, 1.8, 0.8, Math.PI / 2]}}),
             P.startStateText({...base, operator_start: true}), P.startStateText({...base, operator_start: false})];
out.sig = P.statusSig(d5) === P.statusSig({...d5, register_serial: 3});
// 10b-2: the refused B plan's preview bound by the next confirmation (this pallet's only), its line and warnings
const prev = {hash: "abcdef0123456789", pallet_id: "P-S10", poses: [[0, 0, 0], [1, 0, 0]]};
const bc = {pallet_id: "P-S10", register_serial: 2, key: "k0123456789abcde", hull: [3, 0, 0.5, 0.6, 0],
            area: [1.5, 0, 2, 1, 0], stand: [1, 0, 0]};
out.bFields = [P.startFields(reg, {...d5, b_confirm: bc, b_preview: prev}),
               P.startFields(reg, {...d5, b_confirm: bc, b_preview: {...prev, pallet_id: "Q"}}),
               P.startFields(reg, {...d5, b_confirm: {pallet_id: "P-S10", register_serial: 2, refusal: "b_range_unknown"}}),
               P.startFields(reg, {...d5, b_preview: prev})];  // an A registration: nothing of B's
out.bKeys = [P.checksKey({...d5, b_confirm: bc}, {lease_id: "L"}, reg, ["t"]) === P.checksKey({...d5, b_confirm: {...bc, key: "other"}}, {lease_id: "L"}, reg, ["t"]),
             P.statusSig({...d5, b_preview: prev}) === P.statusSig({...d5, b_preview: {...prev, hash: "x"}})];
out.bText = [P.bStartText({...d5, b_confirm: bc, b_start_warnings: ["slam_bound_unqualified", "mount_unmeasured"], b_preview: prev}),
             P.bStartText({...d5, b_start_warnings: []}), P.bStartText(null),
             P.bStartText({...d5, b_confirm: {...bc, stand_moved_back_m: 0.0421}, b_start_warnings: []})];
// round 2 P3: the mission line says why an ended mission ended, not while it runs
const ex = (c) => ({text: `T(${c})`, code: c});
out.mLine = [P.missionLine({mission: {status: "cancelled", end_reason: "b_geometry_changed"}}, ex),
             P.missionLine({mission: {status: "running", end_reason: "b_geometry_changed"}}, ex),
             P.missionLine({mission: {status: "idle", end_reason: null}}, ex), P.missionLine(null, ex)];
out.newerList = [P.startFields(reg, d5, {targets_revision: 6}), P.startFields(reg, d5, {targets_revision: 5})];
const rr = {pallet_id: "P-S10", register_serial: 2, targets_revision: 5, region: [1, 2, 1.8, 0.8, 0]};
const d5r = {...d5, register_region: rr};
out.region = [P.confirmRegion(reg, d5r), P.confirmRegion({...reg, serial: 1}, d5r),
              P.confirmRegion({...reg, pallet: "Q"}, d5r), P.confirmRegion(reg, d5), P.confirmRegion(null, d5r),
              P.confirmRegion(reg, {...d5r, targets_revision: 6}),   // the list moved on since the registration
              P.confirmRegion({...reg, session_epoch: 2}, d5r),
              P.confirmRegion(reg, d5r, {targets_revision: 6}),     // the targets message is newer
              P.confirmRegion(reg, {...d5r, relocalize_generation: 3}),  // a relocalization open
              P.confirmRegion(reg, {...d5r, still_serial: null})];      // not standing
out.regionText = P.regionText([1, 2, 1.8, 0.8, 0]);
out.cRegionText = P.regionText([1, 2, 1.8, 0.8, 0], "c_region");
const cc = {pallet_id: "P-S10", register_serial: 2, region: [1, 2, 1.2, 1.3, 0],
            budget: {need_m: 0.0612, m_eff_m: 0.045, fits: false},
            warnings: ["fork_trial_nominal", "fork_fit_estimated", "fork_config_unmeasured", "d7_budget"]};
out.cText = [P.bStartText({...d5, c_confirm: cc, b_start_warnings: []}),
             P.bStartText({...d5, c_confirm: {...cc, budget: {missing: ["fork_fit"]}, warnings: ["d7_budget"]},
                           b_start_warnings: []}),
             P.bStartText({...d5, c_confirm: {...cc, warnings: ["fork_trial_nominal"]}, b_start_warnings: []})];
const g = {session_epoch: 3, lease_id: "L1"};
const k0 = P.checksKey(d5r, g, reg, out.texts);
out.keys = [k0 === P.checksKey(d5r, g, reg, out.texts),
            k0 === P.checksKey(d5r, {...g, lease_id: "L2"}, reg, out.texts),          // another lease
            k0 === P.checksKey(d5r, g, {...reg, pose: [1.5, 2, 0]}, out.texts),       // another registered pose
            k0 === P.checksKey({...d5r, relocalize_generation: 4}, g, reg, out.texts), // a relocalization
            k0 === P.checksKey({...d5r, still_serial: 8}, g, reg, out.texts),         // moved and stood again
            P.checksKey(d5r, g, null, out.texts)];
out.wait = [P.confirmWaitText(reg, d5r), P.confirmWaitText(reg, {...d5r, relocalize_generation: 3}),
            P.confirmWaitText(reg, {...d5r, still_serial: null}), P.confirmWaitText(null, d5r),
            P.confirmWaitText(reg, base)];
const opb = (st) => Object.fromEntries(P.bypassButtons(st, true).map((b) => [b.check, b.enabled]));
out.opButtons = [opb({...d5, operating: true}), opb({...base, operating: false})];
console.log(JSON.stringify(out));
"""


def test_the_u3c_precondition_rows_and_pallet_confirmation(tmp_path):
    """U3c (operating plan 2.6, 2.9): the rows' colours and words, the six lines, the start request's fields."""
    script = tmp_path / "u3c.mjs"
    script.write_text(U3C_DRIVER % (ROOT / "console/web/js/realpanel.js").as_posix())
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert [(r["cls"], r["text"]) for r in out["rows"]] == [
        ("pass", "조립 통과: C1 · C2"),
        ("bypassed", "우회 중: C7 IMU (기울기 감시 꺼짐)"),
        ("blocked", "C8 D5 포켓 막힘 · <d5_pocket:no_depth_source>"),
        ("pass", "C8 팔레트 확인 통과"),
        ("note", "C5 스캔 · 최근 거부: <frame:stale>"),
        ("note", "C5 스캔 · 거부 없음"),
        ("blocked", "C9 odd 막힘"),  # a state this console does not know reads as blocked
    ]
    assert out["noRows"] == [[], [], []]
    assert [(r["key"], r["cls"], r["text"]) for r in out["sparse"]] == [
        ("sparse:lidar", "warn", "경고: lidar 스캔 성김 · 유효 빔 18 % (최저 12 %) · 장애물 판정에는 쓰고 SLAM 에는 안 넣음"),
        ("sparse:rear", "warn", "경고: rear 스캔 비어 있음 · 장애물 판정에 못 씀 (계속되면 정지)"),
    ]
    assert out["noSparse"] == [[], [], [], []]
    assert [(r["key"], r["cls"], r["text"]) for r in out["noReturn"]] == [
        ("no_return:mount", "warn", "경고: LiDAR 장착 위치 미측정 · 무반사 빔을 공칭 장착 기준으로 1.5 m 까지 빈 곳으로 지움"),
        ("no_return:ring", "warn", "경고: 무반사 지움 꺼진 방향 40° (센서 0.25 m 원이 차체 밖)"),
        ("no_return:closed:lidar", "warn",
         "경고: lidar 반환 없는 구역 2 개 (-180–-160°, 0–20°) · 그 방향 무반사는 모름으로 둠"),
        ("no_return:mode:rear", "warn", "경고: rear 무반사 표시 없는 스캔 형식(nan0) · 빈 방향을 지우지 않음"),
    ]
    assert out["noReturnQuiet"] == [[], [], [], []]
    assert out["texts"] == ["포크가 포켓 밖에 있음", "포켓 둘이 비어 있음", "팔레트 윗면과 등록 사각형 안에 다른 물체 없음",
                            "승강 목표 0.204 m + 팔레트 높이까지 위 공간 비어 있음", "빈 포크·승강 내림",
                            "C11 에서 승인한 시험 팔레트 P-S10, 질량 4.56 kg 이하"]  # as approved, not rounded
    assert out["noTexts"] == [None, None]
    assert out["textsNoLoad"][3] == "승강 목표 — m + 팔레트 높이까지 위 공간 비어 있음"
    assert out["textsNoLoad"][5] == "C11 에서 승인한 시험 팔레트 —, 질량 — kg 이하"
    assert out["fields"][0] == {"pallet_id": "P-S10", "targets_revision": 5, "register_serial": 2, "still_serial": 7}
    assert out["fields"][1] == {} and out["fields"][2] == {}  # no per-pallet confirmation: as before
    assert out["fields"][3:] == [None] * 7  # another serial, revision or session, none registered, no status, moving
    assert out["bFields"][0]["b_preview"] == "abcdef0123456789" and out["bFields"][0]["b_key"] == "k0123456789abcde"
    assert "b_preview" not in out["bFields"][1] and out["bFields"][1]["b_key"] == "k0123456789abcde"
    assert out["bFields"][2] is None  # no drawn geometry: nothing to confirm
    assert "b_key" not in out["bFields"][3] and "b_preview" not in out["bFields"][3]
    assert out["bKeys"] == [False, False]  # a new geometry or preview unticks and voids a press
    assert "계획값" in out["bText"][0] and "공칭값" in out["bText"][0] and "abcdef01" in out["bText"][0]
    assert out["bText"][1:3] == ["", ""] and "42 mm 뒤로" in out["bText"][3]
    assert out["mLine"] == ["미션 cancelled · T(b_geometry_changed) (b_geometry_changed)", "미션 running", "미션 idle",
                            "미션 —"]
    assert out["state"][0] == "확인됨 · P-S10 · 등록 #2 · 영역 중심 (1.00, 2.00) m · 1.80×0.80 m · 90.0°"
    assert out["state"][1:] == ["확인됨", ""]
    assert out["sig"] is False  # a press drawn for one registration is not taken for the next
    assert out["newerList"] == [None, {"pallet_id": "P-S10", "targets_revision": 5, "register_serial": 2,
                                       "still_serial": 7}]
    assert out["region"] == [[1, 2, 1.8, 0.8, 0]] + [None] * 9  # only this console's current registration
    assert out["regionText"].endswith("중심 (1.00, 2.00) m · 1.80×0.80 m · 0.0°")
    assert "팔레트 + 띠" in out["regionText"] and "자세 오차 + 격자 여유" in out["cRegionText"]
    assert "필요 61 mm > 날 여유 45 mm" in out["cText"][0] and "추정값" in out["cText"][0]
    assert "공칭값(19 cm)" in out["cText"][0]
    assert "계산하지 못했습니다(fork_fit)" in out["cText"][1] and out["cText"][2] == ""
    assert out["keys"] == [True, False, False, False, False, ""]
    assert out["wait"][0] == "" and out["wait"][1].startswith("재위치가 끝나면") and out["wait"][2].startswith("차가 서면")
    assert out["wait"][3].startswith("팔레트를 (다시) 등록") and out["wait"][4] == ""  # no confirmation on this run  # the ticks are bound to the lease, pose and generation
    assert out["opButtons"][0]["layer_timing"] is False and out["opButtons"][0]["operator_start"] is False
    assert out["opButtons"][0]["imu"] is True and out["opButtons"][1]["layer_timing"] is True
    assert out["opButtons"][1]["operator_start"] is True
