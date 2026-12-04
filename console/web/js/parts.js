// The S6 bridge's DEGRADE session (docs/plans/2026-12-04-teleop-degraded-parts.md 2.7-2.8): the parts table, the
// open-loop duty cap and the operator's off per part. Pure: ui.js draws it, main.js sends the requests.

const LIDAR_WHY = { not_given: "스캔 소켓 없음", mount_unmeasured: "장착 미측정", socket_bind_failed: "소켓 바인딩 실패" };
const UNCONFIRMED = { still_under_duty: "구동 중 정지", other_moved: "좌우 불일치", both_still: "둘 다" };
const OFFABLE = ["steering", "lift", "mt_left", "mt_right"];

function mtText(w, evidence, estimate) {
  const base = !w ? "—"
    : w.state === "ok" ? "정상 · 제어 미사용(개루프)"
    : w.state === "unobserved" ? "미관측 → 속도 미측정"
    : w.state === "unconfirmed" ? `이동 미확인(${UNCONFIRMED[w.reason] ?? w.reason ?? "원인 미확인"}) → 속도·위치 미측정`
    : w.reason === "off" ? "끔(운전자) → 속도·위치 미측정"
    : w.reason === "not_installed" ? "미장착 → 속도·위치 미측정"
    : w.reason === "polarity" ? "없음 · MT 극성 이상 → 속도·위치 제외"
    : "없음 · MT 이상 관측(상세 원인 미확인) → 속도·위치 제외";
  const est = estimate ? ` · 속도 추정 ${estimate.mps.toFixed(2)} m/s · 판정엔 미측정` : "";
  return base + est + (evidence ? "" : " · 실차 방향 미기록");
}

function cls(text) {
  return /^정상|^미사용/.test(text) ? "ok" : /^끔/.test(text) ? "muted" : "warn";
}

export function partsRows(parts, estimate = null) {
  if (!parts || parts.degrade !== true) return [];
  const off = parts.off ?? {};
  const wheels = parts.mt?.wheels ?? [];
  const ev = parts.direction_evidence ?? [null, null];
  const steer = off.steering ? "끔(운전자) → 직진만 · 진행 방향 미측정"
    : parts.steering === "unknown" ? "없음 → 조향 꺼짐 · 진행 방향 미측정" : "정상";
  const lift = off.lift ? "끔(운전자) → 포크 꺼짐" : parts.lift === "missing" ? "없음 → 포크 꺼짐" : "정상";
  const l = parts.lidar ?? { state: "ok" };
  const lidar = l.state === "unconfigured" ? `미구성 · 장애물 정지 꺼짐 (${LIDAR_WHY[l.reason] ?? l.reason})`
    : l.state === "unjudgeable" ? `판단 불가(${l.reason}) → 장애물 정지 꺼짐`
    : l.state === "synthetic" ? "모형 허가(리허설)" : "정상";
  const rows = [
    ["steering", "조향 KTH", steer],
    ["lift", "승강 KTH", lift],
    ["mt_left", "MT L", mtText(wheels[0], ev[0], estimate?.wheel === 0 ? estimate : null)],
    ["mt_right", "MT R", mtText(wheels[1], ev[1], estimate?.wheel === 1 ? estimate : null)],
    ["lidar", "라이다", lidar],
    ["imu", "IMU", "미사용"],
    ["camera", "카메라", "미사용"],
  ];
  return rows.map(([part, label, text]) => ({
    part, label, text, cls: cls(text), offable: OFFABLE.includes(part), off: Boolean(off[part]),
  }));
}

// The cap line (always shown while DEGRADE, the lead's condition (a)) and the fore-aft input's real state
// (``released`` true / false / null, inputs.js driveReleased).
export function capView(parts, released, permit = null) {
  if (!parts || parts.degrade !== true) return null;
  const cap = Number(parts.duty_cap);
  const latched = permit && permit.latched && Object.keys(permit.latched).length > 0;
  const text = `개루프(DEGRADE) · duty 상한 ${cap.toFixed(2)}`
    + (latched ? ` → 지금 ${(cap * 0.5).toFixed(2)} (장애물 정지 해제 · 현재 키 입력으로 주행 가능)` : "");
  const input = `전후 입력: ${released === true ? "놓음" : released === false ? "누름" : "알 수 없음"}`;
  return { text, input, value: cap };
}

// The parts_set a toggle sends (steering / lift: the next ARM; an MT: at once, host side); null for a part that
// cannot be switched off.
export function offRequest(parts, part) {
  if (!parts || !OFFABLE.includes(part)) return null;
  return { part, off: !(parts.off ?? {})[part] };
}
