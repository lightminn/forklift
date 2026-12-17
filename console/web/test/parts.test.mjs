import { test } from "node:test";
import assert from "node:assert/strict";
import { partsRows, capView, offRequest, releasedField, sessionLines } from "../js/parts.js";

// The S6 bridge's DEGRADE parts table (docs/plans/2026-12-04-teleop-degraded-parts.md 2.7-2.8).
const wheel = (state, reason = null) => ({ state, reason, count: 0, opposite_counts: 0, opposite_total: 0 });
const parts = (o = {}) => ({
  degrade: true, duty_cap: 0.3, steering: "ok", lift: "ok", off: { steering: false, lift: false, mt_left: false, mt_right: false },
  mt: { measured: false, wheels: [wheel("ok"), wheel("ok")], duty_sign: [1, 1] },
  direction_evidence: [{ record: "docs/validation/x.md", date: "2026-11-26" }, null],
  lidar: { state: "ok", reason: null }, imu: "unused", camera: "unused", ...o,
});
const row = (rows, part) => rows.find((r) => r.part === part);

test("no parts table outside a DEGRADE session", () => {
  assert.deepEqual(partsRows(null), []);
  assert.equal(capView(null, null), null);
});

test("the seven rows in order, a sound MT shown as unused for control", () => {
  const rows = partsRows(parts());
  assert.deepEqual(rows.map((r) => r.label), ["조향 KTH", "승강 KTH", "MT L", "MT R", "라이다", "IMU", "카메라"]);
  assert.match(row(rows, "mt_left").text, /정상 · 제어 미사용\(개루프\)/);
  assert.equal(row(rows, "imu").text, "미사용");
  assert.equal(row(rows, "imu").offable, false);
});

test("a wheel without direction evidence says so on its row, always", () => {
  const rows = partsRows(parts());
  assert.doesNotMatch(row(rows, "mt_left").text, /실차 방향 미기록/);
  assert.match(row(rows, "mt_right").text, /실차 방향 미기록/);
  assert.match(partsRows(parts({ mt: { wheels: [wheel("missing", "diag"), wheel("missing", "not_installed")] } }))
    .find((r) => r.part === "mt_right").text, /실차 방향 미기록/);
});

test("a wheel seen turning the other way says the sign is not applied yet (plan 2.8)", () => {
  const ev = [{ record: "x.md", date: "2026-11-26", observed: "same" },
    { record: "y.md", date: "2026-12-05", observed: "reversed" }];
  const rows = partsRows(parts({ direction_evidence: ev }));
  assert.match(row(rows, "mt_right").text, /실차 방향 반대 관측 · 부호 미반영/);
  assert.doesNotMatch(row(rows, "mt_right").text, /실차 방향 미기록/);
  assert.doesNotMatch(row(rows, "mt_left").text, /반대 관측|미기록/);
  assert.equal(row(rows, "mt_right").cls, "warn");
});

test("a reversed wheel whose sign has since been changed reads as applied; a same one changed since warns", () => {
  // Codex impl review round 25 P2-2: the evidence names the duty_sign it was seen under
  const ev = [{ record: "x.md", date: "2026-11-26", observed: "same", duty_sign: 1 },
    { record: "y.md", date: "2026-12-05", observed: "reversed", duty_sign: 1 }];
  const before = partsRows(parts({ direction_evidence: ev }));
  assert.match(row(before, "mt_right").text, /실차 방향 반대 관측 · 부호 미반영/);
  const mt = { measured: false, wheels: [wheel("ok"), wheel("ok")], duty_sign: [-1, -1] };
  const after = partsRows(parts({ direction_evidence: ev, mt }));
  assert.match(row(after, "mt_right").text, /실차 방향 반대 관측 · 부호 반영\(−1\)/);
  assert.doesNotMatch(row(after, "mt_right").text, /미반영/);
  assert.equal(row(after, "mt_right").cls, "ok");
  assert.match(row(after, "mt_left").text, /관측 뒤 부호 바뀜 · 방향 재확인 필요/);
  assert.equal(row(after, "mt_left").cls, "warn");
});

test("each state reads as what it takes away", () => {
  const rows = partsRows(parts({
    steering: "unknown", lift: "missing",
    mt: { wheels: [wheel("unconfirmed", "other_moved"), wheel("missing", "polarity")] },
    lidar: { state: "unjudgeable", reason: "scan_stale" },
  }));
  assert.match(row(rows, "steering").text, /없음 → 조향 꺼짐 · 진행 방향 미측정/);
  assert.match(row(rows, "lift").text, /없음 → 포크 꺼짐/);
  assert.match(row(rows, "mt_left").text, /이동 미확인\(좌우 불일치\)/);
  assert.match(row(rows, "mt_right").text, /MT 극성 이상/);
  assert.match(row(rows, "lidar").text, /판단 불가\(scan_stale\) → 장애물 정지 꺼짐/);
  assert.equal(row(rows, "steering").cls, "warn");
  const unobs = partsRows(parts({ mt: { wheels: [wheel("unobserved"), wheel("missing", "not_installed")] },
    lidar: { state: "unconfigured", reason: "mount_unmeasured" } }));
  assert.match(row(unobs, "mt_left").text, /미관측/);
  assert.match(row(unobs, "mt_right").text, /미장착/);
  assert.match(row(unobs, "lidar").text, /미구성 · 장애물 정지 꺼짐 \(장착 미측정\)/);
});

test("the operator's off: shown as off, the toggle names the next state, MT off is host side at once", () => {
  const p = parts({ off: { steering: true, lift: false, mt_left: true, mt_right: false },
    mt: { wheels: [wheel("missing", "off"), wheel("ok")] } });
  const rows = partsRows(p);
  assert.match(row(rows, "steering").text, /끔\(운전자\)/);
  assert.equal(row(rows, "steering").offable, true);
  assert.equal(row(rows, "steering").off, true);
  assert.match(row(rows, "mt_left").text, /끔\(운전자\)/);
  assert.deepEqual(offRequest(p, "steering"), { part: "steering", off: false });
  assert.deepEqual(offRequest(p, "lift"), { part: "lift", off: true });
  assert.deepEqual(offRequest(p, "lidar"), { part: "lidar", off: true });
});

test("the lidar alone can be switched off at once and back on; an unconfigured one cannot (review item 20)", () => {
  const on = partsRows(parts());
  assert.equal(row(on, "lidar").offable, true);
  const p = parts({ off: { steering: false, lift: false, mt_left: false, mt_right: false, lidar: true },
    lidar: { state: "off", reason: "operator" } });
  const rows = partsRows(p);
  assert.match(row(rows, "lidar").text, /^끔\(운전자\) → 장애물 정지 꺼짐/);
  assert.equal(row(rows, "lidar").cls, "muted");
  assert.equal(row(rows, "lidar").off, true);
  assert.deepEqual(offRequest(p, "lidar"), { part: "lidar", off: false });
  const none = parts({ lidar: { state: "unconfigured", reason: "not_given" } });
  assert.equal(row(partsRows(none), "lidar").offable, false);
  assert.equal(offRequest(none, "lidar"), null);
});

test("the cap shows open loop, the value and the cap in force while halved, and the drive input's state", () => {
  assert.deepEqual(capView(parts(), true), { text: "개루프(DEGRADE) · duty 상한 0.30", input: "전후 입력: 놓음", value: 0.3 });
  const half = capView(parts(), false, { latched: { "1": "blocked_front" }, duty_now: 0.15 });
  assert.equal(half.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0.15 (장애물 정지 해제 · 현재 키 입력으로 주행 가능)");
  assert.equal(half.input, "전후 입력: 누름");
  assert.equal(capView(parts(), null).input, "전후 입력: 알 수 없음");
});

test("an estimate from one wheel is shown as an estimate only", () => {
  const rows = partsRows(parts(), { wheel: 0, mps: 0.123 });
  assert.match(row(rows, "mt_left").text, /속도 추정 0\.12 m\/s · 판정엔 미측정/);
});

test("the duty in force is the host's: half the effective cap while latched, the lower teleop cap shown", () => {
  // Codex impl review P1-5: the teleop command cap (duty 0.106 straight) is below the operator's 0.30
  const half = capView(parts(), false, { latched: { "1": "blocked" }, duty_now: 0.053 });
  assert.match(half.text, /→ 지금 0\.05 /);
  const lower = capView(parts(), true, { latched: {}, duty_now: 0.106 });
  assert.equal(lower.text, "개루프(DEGRADE) · duty 상한 0.30 (직진 실효 0.11)");
  // Codex impl review round 25 P2-1: taken at a turn, it is the outer wheel's
  const turn = capView(parts(), true, { latched: {}, duty_now: 0.12, duty_turning: true });
  assert.equal(turn.text, "개루프(DEGRADE) · duty 상한 0.30 (선회 바깥 바퀴 실효 0.12)");
  // round 26 P2-2: a stop above the cap holds the output at 0, latched or not -- never "the keys drive"
  const held = capView(parts(), false, { latched: { "1": "blocked" }, duty_now: 0, stopped: "state_delay_over_budget" });
  assert.equal(held.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0 (상위 정지: 상태 지연 초과)");
  const held2 = capView(parts(), false, { latched: {}, duty_now: 0, stopped: "synthetic_scan" });
  assert.equal(held2.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0 (상위 정지: 모형 스캔)");
  const op = capView(parts(), false, { latched: { "1": "blocked" }, duty_now: 0, stopped: "stop" });
  assert.equal(op.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0 (정지: STOP)");
  const blk = capView(parts(), false, { latched: { "-1": "blocked" }, duty_now: 0, stopped: "blocked" });
  assert.equal(blk.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0 (정지: 진행 방향 허가 0)");
  const rw = capView(parts(), false, { latched: { "1": "blocked" }, duty_now: 0, stopped: "reverse_wait" });
  assert.equal(rw.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0 (정지: 방향 전환 대기)");
  const dis = capView(parts(), false, { latched: {}, duty_now: 0, stopped: "disarmed" });
  assert.equal(dis.text, "개루프(DEGRADE) · duty 상한 0.30 → 지금 0 (정지: 무장 해제)");
});

test("an off for the next arming reads as such, and so does an on", () => {
  const rows = partsRows(parts({ steering: "off_next", lift: "on_next",
    off: { steering: true, lift: false, mt_left: false, mt_right: false } }));
  assert.match(row(rows, "steering").text, /정상 · 끔 예약\(다음 무장부터\)/);
  assert.match(row(rows, "lift").text, /끔\(운전자\) · 켬 예약\(다음 무장부터\)/);
  assert.equal(row(rows, "lift").off, false); // the toggle follows the request: it switches off again
});

test("the session lines: the applied duty, a reversal waiting, the board and host build and the calibration", () => {
  const p = parts({ applied_duty: [0.05, -0.0412], reverse_wait: true,
    identity: { usb_product: "forklift-fw degrade", host_commit: "0123456789abcdef", calibration_id: "cal-7" } });
  assert.deepEqual(sessionLines(p), ["적용 duty L 0.050 · R -0.041", "방향 전환 대기",
    "보드 forklift-fw degrade · 호스트 01234567 · 보정 cal-7"]);
  assert.deepEqual(sessionLines(parts({ applied_duty: [0, 0], reverse_wait: false,
    identity: { usb_product: null, host_commit: null, calibration_id: null } })),
  ["적용 duty L 0.000 · R 0.000", "보드 모름 · 호스트 모름 · 보정 모름"]);
  assert.deepEqual(sessionLines(null), []);
});

test("drive_input_released goes only to a DEGRADE session (Codex impl review P2-5)", () => {
  assert.equal(releasedField({ parts: { degrade: true } }, false), false);
  assert.equal(releasedField({ parts: { degrade: true } }, null), null);
  assert.equal(releasedField({ parts: null }, true), undefined);
  assert.equal(releasedField({}, true), undefined);
  assert.equal(releasedField(null, true), undefined);
});

test("a lift without its encoder is moved with R1 and L1 by eye (lift by drive time)", () => {
  const lift = (o) => row(partsRows(parts({ lift: "missing", lift_jog: { lower: { available: true, why: null, active: false },
    raise: { available: true, why: null, active: false, duty: 0.2 }, ...o } })), "lift").text;
  assert.equal(lift({}), "없음 · R1 올리기 · L1 내리기(한 번에 3초) — 눈으로 보고 조작 · 높이 모름");
  assert.match(lift({ raise: { available: true, active: true, duty: 0.25 } }), /^없음 · R1 올리는 중\(duty 0.25\)/);
  assert.match(lift({ lower: { available: true, active: true } }), /L1 내리는 중/);
  assert.match(lift({ raise: { available: false, why: "board_no_raise", active: false, duty: 0.15 } }),
    /^없음 → 포크 꺼짐 · L1 로 내릴 수 있음/);
});

test("the lift row says the fork stands at an end and why a press waits (item 6)", () => {
  const j = (o) => ({ state: "keep", dir: 0, dirs: [-1, 1], why: null, at_end: null, settled: true, ...o });
  assert.match(row(partsRows(parts({ lift_jog: j({ at_end: "high", dirs: [-1] }) })), "lift").text,
    /^정상 · 상단 끝 — 더 올라가지 않음 · 적재·포켓 판정 없음/);
  assert.match(row(partsRows(parts({ lift_jog: j({ at_end: "low" }) })), "lift").text, /하단 끝 — 더 내려가지 않음/);
  assert.match(row(partsRows(parts({ lift_jog: j({ state: "jog", dir: 1 }) })), "lift").text, /올리는 중/);
  assert.match(row(partsRows(parts({ lift_jog: j({ state: "hold", settled: false }) })), "lift").text, /멈추는 중\(바퀴 0\)/);
  assert.match(row(partsRows(parts({ lift_jog: j({ why: "wheels_settling", dirs: [] }) })), "lift").text,
    /R1\/L1 대기: 바퀴 정지 1 s 대기/);
  assert.equal(row(partsRows(parts({ lift_jog: j({ at_end: "high" }) })), "lift").cls, "ok");
});
