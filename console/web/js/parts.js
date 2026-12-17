// The S6 bridge's DEGRADE session (docs/plans/2026-12-04-teleop-degraded-parts.md 2.7-2.8): the parts table, the
// open-loop duty cap and the operator's off per part. Pure: ui.js draws it, main.js sends the requests.

const LIDAR_WHY = { not_given: "스캔 소켓 없음", mount_unmeasured: "장착 미측정", socket_bind_failed: "소켓 바인딩 실패" };
const UNCONFIRMED = { still_under_duty: "구동 중 정지", other_moved: "좌우 불일치", both_still: "둘 다" };
// a STOP, no arming or a stop above the cap holds the output at 0 whatever the latch (Codex impl review rounds
// 26-27 P2-2)
const STOPPED = { state_delay_over_budget: "상위 정지: 상태 지연 초과", synthetic_scan: "상위 정지: 모형 스캔",
  stop: "정지: STOP", disarmed: "정지: 무장 해제", blocked: "정지: 진행 방향 허가 0",
  reverse_wait: "정지: 방향 전환 대기" };
// lidar: switched off at once, host side (hardware-day review item 20); only when one is configured
const OFFABLE = ["steering", "lift", "mt_left", "mt_right", "lidar"];

// ``sign``: the wheel's duty_sign in force (parts.mt.duty_sign); the evidence names the one it was seen under
// (Codex impl review round 25 P2-2), so a reversal applied since reads as applied and a sign changed after a
// same-way record warns.
function dirText(evidence, sign) {
  if (!evidence) return " · 실차 방향 미기록";
  const seen = evidence.duty_sign;
  const changed = (seen === 1 || seen === -1) && (sign === 1 || sign === -1) && seen !== sign;
  if (evidence.observed === "reversed") {
    return changed ? ` · 실차 방향 반대 관측 · 부호 반영(${sign < 0 ? "−1" : "+1"})` : " · 실차 방향 반대 관측 · 부호 미반영";
  }
  return changed ? " · 관측 뒤 부호 바뀜 · 방향 재확인 필요" : "";
}

function mtText(w, evidence, estimate, sign) {
  const base = !w ? "—"
    : w.state === "ok" ? "정상 · 제어 미사용(개루프)"
    : w.state === "unobserved" ? "미관측 → 속도 미측정"
    : w.state === "unconfirmed" ? `이동 미확인(${UNCONFIRMED[w.reason] ?? w.reason ?? "원인 미확인"}) → 속도·위치 미측정`
    : w.reason === "off" ? "끔(운전자) → 속도·위치 미측정"
    : w.reason === "not_installed" ? "미장착 → 속도·위치 미측정"
    : w.reason === "polarity" ? "없음 · MT 극성 이상 → 속도·위치 제외"
    : "없음 · MT 이상 관측(상세 원인 미확인) → 속도·위치 제외";
  const est = estimate ? ` · 속도 추정 ${estimate.mps.toFixed(2)} m/s · 판정엔 미측정` : "";
  return base + est + dirText(evidence, sign);
}

function cls(text) {
  // a wheel seen turning the other way warns whatever its MT reads (plan 2.8)
  return /부호 미반영|방향 재확인 필요/.test(text) ? "warn" : /^정상|^미사용/.test(text) ? "ok" : /^끔/.test(text) ? "muted" : "warn";
}

// The real truck's R1/L1 lift (hardware-day review item 6): what the fork does now, whether it stands at an end
// (the board holds it there: no further that way) and why a press would not move it.
const LIFT_WHY = { drive_input: "전후 입력 중", wheels_settling: "바퀴 정지 1 s 대기", stand_unconfirmed: "정지 미확인",
  lift_unmeasured: "높이 미측정", lift_off: "꺼짐", policy: "주행 금지 상태", motion_held: "요청 처리 중",
  not_armed: "무장 전" };
function liftJogText(j) {
  if (!j) return "";
  const end = j.at_end === "low" ? " · 하단 끝 — 더 내려가지 않음" : j.at_end === "high" ? " · 상단 끝 — 더 올라가지 않음" : "";
  const now = j.state === "jog" ? (j.dir > 0 ? " · 올리는 중" : " · 내리는 중")
    : j.state === "hold" && j.settled === false ? " · 멈추는 중(바퀴 0)" : "";
  const why = j.why && j.state !== "jog" && LIFT_WHY[j.why] && j.why !== "not_armed" ? ` · R1/L1 대기: ${LIFT_WHY[j.why]}` : "";
  return now + end + why + " · 적재·포켓 판정 없음 — 눈으로 확인";
}

// Lift L2a-2: a multi-turn lift its sensor cut may still be lowered with L1, open loop -- the height is unknown, so
// the operator watches the forks (the board stops on the bottom current, a standing count or 3 s per press).
export function liftLowerText(j) {
  const l = j?.lower, r = j?.raise;
  if (!l) return "";
  // lift by drive time (docs/plans/2026-12-17-lift-by-drive-time.md 3): R1 raises too, at the file's duty
  const watch = " — 눈으로 보고 조작 · 높이 모름";
  if (r?.why === "lift_timed_unreadable") return " · R1/L1 꺼짐: 승강 설정(lift_timed.yaml)을 못 읽음";
  if (r?.active) return ` · R1 올리는 중(duty ${Number(r.duty).toFixed(2)})` + watch;
  if (r?.available && !l.active) return " · R1 올리기 · L1 내리기(한 번에 3초)" + watch;
  // plan 2026-12-11-fw-minimal-stops row 25: the board runs another calibration -- it still lowers, with this said
  const cal = l.calibration_mismatch ? " · 보정값 불일치(승강 높이 신뢰 낮음)" : "";
  if (l.active) return " · L1 내리는 중 — 눈으로 보고 내림 · 위치 모름" + cal;
  if (l.why === "release_first") return " · L1 을 뗐다가 다시 누르면 내림" + cal;
  return l.available ? " · L1 로 내릴 수 있음 — 눈으로 보고 내림 · 위치 모름" + cal : "";
}

// The board reads the steering sensor's raw 0 since boot as a stuck-low line (firmware abs_axis.h): a small turn by
// hand clears it (2026-12-08)
export function steerRawZeroText(parts) {
  return parts?.raw_zero?.steering ? " · 조향 센서가 원시 0 — 손으로 조금 돌리면 풀림" : "";
}

export function partsRows(parts, estimate = null) {
  if (!parts || parts.degrade !== true) return [];
  const off = parts.off ?? {};
  const wheels = parts.mt?.wheels ?? [];
  const ev = parts.direction_evidence ?? [null, null];
  const sign = parts.mt?.duty_sign ?? [null, null];
  // the operator's off goes out with the next ARM (plan 2.7): "off_next" / "on_next" while an arming runs without
  // it or with it
  const steer = parts.steering === "off_next" ? "정상 · 끔 예약(다음 무장부터)"
    : parts.steering === "on_next" ? "끔(운전자) · 켬 예약(다음 무장부터)"
    : parts.steering === "off" || (off.steering && parts.steering !== "unknown") ? "끔(운전자) → 직진만 · 진행 방향 미측정"
    : parts.steering === "unknown" ? "없음 → 조향 꺼짐 · 진행 방향 미측정" + steerRawZeroText(parts) : "정상";
  const lift = parts.lift === "off_next" ? "정상 · 끔 예약(다음 무장부터)"
    : parts.lift === "on_next" ? "끔(운전자) · 켬 예약(다음 무장부터)"
    : parts.lift === "off" || (off.lift && parts.lift !== "missing") ? "끔(운전자) → 포크 꺼짐"
    : parts.lift === "missing" ? (parts.lift_jog?.raise?.available || parts.lift_jog?.raise?.active ? "없음" : "없음 → 포크 꺼짐") + liftLowerText(parts.lift_jog) : "정상" + liftJogText(parts.lift_jog);
  const l = parts.lidar ?? { state: "ok" };
  const lidar = l.state === "unconfigured" ? `미구성 · 장애물 정지 꺼짐 (${LIDAR_WHY[l.reason] ?? l.reason})`
    : l.state === "off" ? "끔(운전자) → 장애물 정지 꺼짐 · 운전자 상한"
    : l.state === "unjudgeable" ? `판단 불가(${l.reason}) → 장애물 정지 꺼짐`
    : l.state === "synthetic" ? "모형 허가(리허설)" : "정상";
  const rows = [
    ["steering", "조향 KTH", steer],
    ["lift", "승강 KTH", lift],
    ["mt_left", "MT L", mtText(wheels[0], ev[0], estimate?.wheel === 0 ? estimate : null, sign[0])],
    ["mt_right", "MT R", mtText(wheels[1], ev[1], estimate?.wheel === 1 ? estimate : null, sign[1])],
    ["lidar", "라이다", lidar],
    ["imu", "IMU", "미사용"],
    ["camera", "카메라", "미사용"],
  ];
  return rows.map(([part, label, text]) => ({
    part, label, text, cls: cls(text), off: Boolean(off[part]),
    offable: OFFABLE.includes(part) && !(part === "lidar" && l.state === "unconfigured"),
  }));
}

// The cap line (always shown while DEGRADE, the lead's condition (a)) and the fore-aft input's real state
// (``released`` true / false / null, inputs.js driveReleased).
// ``permit``: the session's degrade_permit (its duty_now is the duty the effective cap allows the fastest wheel,
// halved while latched -- the teleop command cap may be the lower one; duty_turning: taken at the last turn, the
// outer wheel's, round 25 P2-1).
export function capView(parts, released, permit = null) {
  if (!parts || parts.degrade !== true) return null;
  const cap = Number(parts.duty_cap);
  const latched = permit && permit.latched && Object.keys(permit.latched).length > 0;
  const now = Number.isFinite(permit?.duty_now) ? permit.duty_now : cap * (latched ? 0.5 : 1);
  const stopped = permit?.stopped ? (STOPPED[permit.stopped] ?? permit.stopped) : null;
  const text = `개루프(DEGRADE) · duty 상한 ${cap.toFixed(2)}`
    + (stopped ? ` → 지금 0 (${stopped})` : latched ? ` → 지금 ${now.toFixed(2)} (장애물 정지 해제 · 현재 키 입력으로 주행 가능)`
      : now < cap - 1e-9 ? ` (${permit?.duty_turning === true ? "선회 바깥 바퀴" : "직진"} 실효 ${now.toFixed(2)})` : "");
  const input = `전후 입력: ${released === true ? "놓음" : released === false ? "누름" : "알 수 없음"}`;
  return { text, input, value: cap };
}

// The parts_set a toggle sends (steering / lift: the next ARM; an MT: at once, host side); null for a part that
// cannot be switched off.
export function offRequest(parts, part) {
  if (!parts || !OFFABLE.includes(part)) return null;
  if (part === "lidar" && parts.lidar?.state === "unconfigured") return null;  // nothing to switch off
  return { part, off: !(parts.off ?? {})[part] };
}

// The session's own lines under the table: the duty the board applied, a reversal waiting, which board and host
// build drive and the calibration in force.
export function sessionLines(parts) {
  if (!parts || parts.degrade !== true) return [];
  const d = parts.applied_duty ?? [0, 0];
  const lines = [`적용 duty L ${Number(d[0]).toFixed(3)} · R ${Number(d[1]).toFixed(3)}`];
  if (parts.reverse_wait) lines.push("방향 전환 대기");
  const id = parts.identity ?? {};
  lines.push(`보드 ${id.usb_product ?? "모름"} · 호스트 ${id.host_commit ? String(id.host_commit).slice(0, 8) : "모름"}`
    + ` · 보정 ${id.calibration_id ?? "모름"}`);
  return lines;
}

// The teleop message's drive_input_released: only a DEGRADE session reads it, so nothing else gets the field
// (undefined: the protocol leaves it out).
export function releasedField(st, released) {
  return st?.parts?.degrade === true ? released : undefined;
}
