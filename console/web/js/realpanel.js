// The real truck's operator panel (docs/design/2026-11-19-real-safety-wiring.md 5.1, 5c-1b): the decisions, pure
// (no DOM, no sockets) -- whether the panel shows, the revision a submit names, the operator answer bound to what was
// drawn, the bypass buttons and why one is closed. The wiring lives in main.js.

import { CHECK_LABELS } from "./realstatus.js";
import { recognitionSig, thirdLine } from "./realrecognition.js";

// the checks the operator may bypass (the vehicle's BYPASSABLE, real_loop.py)
export const BYPASSABLE = ["measurement", "odometry", "slam", "layer_timing", "operator_start", "snapshot", "imu",
  "watch_current", "watch_wheel", "start_pose", "d5_pocket", "f1"];
const ACTIVE = ["accepted", "preparing", "running", "paused", "resuming", "held", "cancelling", "recovering"];
const OFF = ["OFF", "LATCHED"];

// Shown once a real_status came (an autonomy executor answers; the teleop bridge, also "real", sends none).
export function panelShown(realStatus) {
  return Boolean(realStatus && realStatus.t === "real_status");
}

// The revision a submit names: the one this session's registration got, unless the vehicle's list has moved past it
// (then register again -- 5c-1b r1 P2-4). null: none usable.
export function submitRevision(registered, status, targets = null) {
  if (!registered || !status || registered.session_epoch !== status.session_epoch) return null;
  // the vehicle's newest revision from either message (r2 P2-4)
  for (const rev of [status.targets_revision, targets && targets.targets_revision]) {
    if (Number.isInteger(rev) && rev > registered.revision) return null;
  }
  return registered.revision;
}

// Whether this console may act from this status: the status is this session's and names this client as the holder
// (5c-1b r1 P2-2: an old session's or connection's status does not open the buttons).
export function statusIsMine(status, generations, clientId) {
  return Boolean(status && generations && status.session_epoch === generations.session_epoch
    && generations.lease_id !== null && status.lease && status.lease.holder === clientId);
}

// The real panel's mission line: its status and, once ended, the reason in words (10b-2, Codex impl round 2 P3).
export function missionLine(st, explain) {
  const m = st?.mission;
  if (!m) return "미션 —";
  const ended = m.end_reason && !ACTIVE.includes(m.status);
  if (!ended) return `미션 ${m.status ?? "—"}`;
  // the summary and the full code (round 3 P3: a real: stop's own cause, e.g. rec_write:camera_changed, stays visible)
  const r = explain(m.end_reason);
  return r.text === m.end_reason ? `미션 ${m.status ?? "—"} · ${r.text}`
    : `미션 ${m.status ?? "—"} · ${r.text} (${m.end_reason})`;
}

// Why the operator may not toggle a bypass now (null: may): the lease, the permit off or latched, no mission.
export function closedWhy(status, hasLease) {
  if (!hasLease) return "조종 권한이 없습니다";
  if (!status) return "실차 상태를 아직 받지 못했습니다";
  if (!OFF.includes(status.permit?.state)) return "무장 중에는 바꿀 수 없습니다";
  if (ACTIVE.includes(status.mission?.status)) return "진행 중인 미션이 있습니다";
  return null;
}

// Why a submit (and the start check) may not go now: as above, and not latched or stopped (a rearm first, r1 P2-6),
// and no bypass toggle still waiting to show in real_status (r1 P2-3).
export function submitClosedWhy(status, hasLease, pendingToggle) {
  const why = closedWhy(status, hasLease);
  if (why) return why;
  // 6a: a mission collection failed on the vehicle -- no new mission until the executor restarts
  if (status.restart_required) return "임무 정리에 실패했습니다 · 실행기를 다시 시작하세요";
  if (status.permit?.state === "LATCHED" || status.mode === "STOPPED") return "재무장이 필요합니다";
  if (pendingToggle) return "우회 변경이 적용되기를 기다립니다";
  return null;
}

// Whether a toggle sent (check, on) shows in the status's bypassed set.
export function toggleShown(toggle, status) {
  if (!toggle || !status) return false;
  const on = Array.isArray(status.bypassed) && status.bypassed.includes(toggle.check);
  return on === toggle.on;
}

// One button per bypassable check: its label, whether it is bypassed now (real_status only), enabled, why not.
export function bypassButtons(status, hasLease) {
  const on = new Set(status && Array.isArray(status.bypassed) ? status.bypassed : []);
  const why = closedWhy(status, hasLease);
  return BYPASSABLE.map((check) => {
    // U3c (Codex round 1 P3-3): what the vehicle refuses on this run is closed here too (real_loop
    // OPERATING_NOT_BYPASSABLE; the per-pallet confirmation without depth, plan 2.6)
    const never = (status && status.operating && check === "layer_timing")
      || (check === "operator_start" && status && Number.isInteger(status.register_serial));
    const w = never ? "이 실행에서는 우회할 수 없습니다" : why;
    return { check, label: CHECK_LABELS[check] ?? check, bypassed: on.has(check), enabled: w === null, why: w };
  });
}

// The operator answer's key, taken when the request is drawn: (session_epoch, kind, serial), or null.
export function answerKey(status) {
  const req = status && status.operator_request;
  if (!req || !Number.isInteger(req.serial)) return null;
  return { session_epoch: status.session_epoch, kind: req.kind, serial: req.serial };
}

// Whether a drawn key still names the open request in the newest status (else the click is dropped).
export function answerStillOpen(key, status) {
  const now = answerKey(status);
  return Boolean(key && now && key.session_epoch === now.session_epoch && key.kind === now.kind
    && key.serial === now.serial);
}

// The pose fields (x m, y m, yaw deg) as the request's pose [x, y, yaw rad], or null when not three finite numbers.
export function poseOf(x, y, yawDeg) {
  const v = [x, y, yawDeg].map((s) => (typeof s === "number" ? s : Number.parseFloat(s)));
  if (!v.every(Number.isFinite)) return null;
  return [v[0], v[1], (v[2] * Math.PI) / 180];
}

// What a click depends on in a status: the session, the holder, the permit and mission, the open operator request,
// the open recovery and the bypassed set (5c-1b r3 P2-1: a fresh status with the same content does not void a click).
export function statusSig(status) {
  if (!status) return null;
  const req = status.operator_request;
  // the control generation too: a second STOP moves it with the same mode (5c-1b r4 P2-1)
  return JSON.stringify([status.session_epoch, status.control_gen ?? null, status.lease ? status.lease.holder : null,
    status.permit?.state,
    status.mission?.status, status.mode, req ? [req.kind, req.serial] : null, status.field_recovery ?? null,
    status.bypassed ?? [], status.targets_revision ?? null,
    status.relocalize_generation ?? null,  // 5c-2: a press is bound to the generation drawn (design 6, 9)
    status.register_serial ?? null,  // U3c: a pallet confirmation is bound to the registration drawn
    status.b_confirm?.key ?? null, status.b_preview?.hash ?? null,  // 10b-2: and to the B geometry drawn
    recognitionSig(status)]);  // 10b-1 (plan 4): the observation, the candidate ids and the recognition registration
}

// 5c-2 (design 6, 8-9): the relocalization row. Shown while a generation is open or a last attempt is to be told.
export function relocalizeView(status) {
  const gen = status && Number.isInteger(status.relocalize_generation) ? status.relocalize_generation : null;
  const r = (status && status.relocalize) || {};
  return {
    open: gen !== null, generation: gen, standing: Boolean(status && status.standing),
    state: r.state ?? "idle", reason: r.reason ?? null, attempt: r.attempt ?? null, kind: r.kind ?? null,
    lastGeneration: r.generation ?? null,
    // the last attempt's gap belongs to its own generation: not shown under a newer one (impl round 1 P2-4)
    gap: Number.isFinite(r.start_pose_m) && (gen === null || r.generation === gen)
      ? `${(r.start_pose_m * 100).toFixed(1)} cm · ${r.start_pose_deg.toFixed(1)}°` : "",
  };
}

// plan 2026-12-10-rate-guard-autonomy-observe D4 (lead 2026-12-10): the MCU clock-rate check at the top of the panel.
// A submit taken before the verdict waits at its ARM and goes by itself; out of range is a stop with its reason.
// Returns {text, warn} or null (verified, or a run without the check).
export function clockRateNotice(status) {
  const r = status && status.rate;
  if (!r || !r.strict) return null;
  if (r.verdict === "out_of_range") {
    return { text: "보드 시계 속도가 범위를 벗어나 멈췄습니다 · 실행기를 다시 켜고, 또 나면 보드 클록(HSE)을 점검하세요", warn: true };
  }
  if (r.verdict === "verified") return null;
  const p = Array.isArray(r.progress_s) ? r.progress_s : null;
  const have = p && Number.isFinite(p[0]) ? Math.round(p[0]) : null;
  if (Number.isFinite(r.holding_arm_s)) {
    return { text: `보드 시계 확인 중 · ${Math.round(r.holding_arm_s)} s — 확인되면 작업이 자동으로 출발합니다`
      + (Number.isFinite(r.hold_limit_s) ? ` (최대 ${Math.round(r.hold_limit_s)} s)` : ""), warn: false };
  }
  return { text: `보드 시계 확인 중${have === null ? "" : ` · ${have} s`} — 지금 작업을 지시해도 확인 뒤 출발합니다`, warn: false };
}

// PR 7 design 6.1, 2: the session's manual-only latch (a declaration ended on a failed match). Read from the latch and
// the slam bypass, never from the SLAM state now: a later ready seed (after an MCU reboot) does not clear it.
export function manualOnlyNotice(status) {
  if (!status || !status.manual_only) return "";
  if (status.manual_only_blocking) {
    return "위치 추정 실패 — 자율은 세션을 다시 시작해야 함(실제 SLAM 응답 없이는 slam 우회로도 출발 불가)";
  }
  return "우회 중: slam(not_localized)";
}

// Why a relocalization button may not be pressed now (null: may): the lease, disarmed, no mission, standing.
export function relocalizeClosedWhy(status, hasLease) {
  const why = closedWhy(status, hasLease);
  if (why) return why;
  if (!Number.isInteger(status.relocalize_generation)) return "다시 확인할 위치가 없습니다";
  if (!status.standing) return "차가 서 있지 않습니다(정지를 기다립니다)";
  return null;
}

// The attempt an ack named (generation, attempt) as real_status tells it: its state, or null while not told yet.
export function relocalizeResult(ack, status) {
  const r = status && status.relocalize;
  // the session too: a reconnect's new session may reuse the generation and attempt numbers (impl round 1 P2-4)
  if (!ack || !r || ack.session_epoch !== status.session_epoch || r.generation !== ack.generation
    || r.attempt !== ack.attempt) return null;
  const gen = Number.isInteger(status.relocalize_generation) ? status.relocalize_generation : null;
  if (gen !== null && gen !== ack.generation) return null; // an older generation's verdict under a newer one
  return { state: r.state, reason: r.reason ?? null };
}

// U3c (docs/plans/2026-11-26-real-operating-assembly.md 2.9): the operating run's precondition rows -- the assembly's
// passed items as one grey line, then C7 IMU, C8 D5 and the pallet confirmation, and the scan source's newest refusal.
// Each row: {key, cls: "pass" | "blocked" | "bypassed" | "note", text}. Empty when the status has no preconditions
// (HIL, replay). rejectText(reason) turns a refusal into the operator's words (profile.js).
const RUNTIME_LABELS = { imu: "IMU", d5_pocket: "D5 포켓", pallet_confirm: "팔레트 확인", scan: "스캔" };
// refusal bundle 2: the warned precondition keys in the operator's words
const PRE_ITEM = { "lidar:mount": "LiDAR 장착 위치", "vehicle:wheel_counts.left": "왼쪽 바퀴 카운트",
  "vehicle:wheel_feedforward": "바퀴 피드포워드", "vehicle:fork_spacing": "포크 중심 간격",
  "vehicle:wheel_counts.right": "오른쪽 바퀴 카운트", "vehicle:wheel_radius": "바퀴 반지름",
  "vehicle:steering_map": "조향 맵", "vehicle:wheel_rate_limit": "바퀴 속도 상한",
  "vehicle:steering_control": "조향 제어 값", "vehicle:steering_control.play_compensation": "바퀴 유격 보상" };
// hardware-day review item 1 (user 2026-12-08): the record items the run goes on without, and why (unset or a bind)
const REC_ITEM = { scan_load: "스캔 부하", scan_coverage: "스캔 덮음", s10_speed: "S10 속도 승인",
  start_taped: "시작점 줄자", firmware_build: "펌웨어 빌드 기록", jetson_load: "Jetson 부하" };
function recordWhy(line) {
  const tail = String(line ?? "").split(":").slice(3).join(":");
  return tail === "unset" ? "기록 없음" : tail ? `어긋남: ${tail}` : "";
}
// lead 2026-12-22 (--attended): what the try with a person beside the truck goes on without, and what stands in for it
const cm = (e) => Number.isFinite(Number(e?.distance_m ?? NaN)) ? `${(Number(e.distance_m) * 100).toFixed(1)} cm` : "거리 기록 없음";
const NO_CHECK = { missing: "없음", old: "12시간이 지남", incomplete: "일부만 있음", board_serial: "다른 보드의 것", product: "다시 굽기 전의 것",
  clock: "시계가 안 맞아 날짜를 모름" };
function stopCheckText(w) {
  const c = w.stop_check ?? {};
  const made = [c.console_stop && `콘솔 ${cm(c.console_stop)}`, c.command_loss && `명령 끊김 ${cm(c.command_loss)}`, c.power_cut && "전원 끄기 확인"]
    .filter(Boolean).join(" · ");
  if (!w.stop_check_why) return `안전 정지 시험은 오늘의 정지 확인으로 대신함(${made})`;
  return `오늘의 정지 확인 ${NO_CHECK[w.stop_check_why] ?? "기록을 읽지 못함"}${made ? `(${made})` : ""} · 달리기 전에 STOP 을 한 번 눌러 보세요`;
}
const ATTENDED_TEXT = {
  "record:s5_safety": stopCheckText,
  "record:iwdg_evidence": () => "보드 감시 타이머 시험 기록 없음 · 다음 굽기 때 확인",
  "record:fault_detection": () => "고장 감지 시험 기록 없음 · 이상하면 STOP",
  "record:lift": () => "승강 시험 기록 없음 · 첫 승강 때 포크와 차를 지켜보세요",
  "record:stop_model": () => "정지 거리 시험 기록 없음 · 설정한 값 사용",
  "layer:permission.stop_model.latency_s": () => "정지 지연 미측정 · 설정한 값 사용",
  "layer:permission.stop_model.decel_mps2": () => "감속도 미측정 · 설정한 값 사용",
  "lidar:first_beam_err_s": () => "라이다 시각 오차는 가정한 값 사용",
};
// lead 2026-12-23: the operating run steers through the truck's measured table; without one it says so and goes on
const LINK_OFF = { absent: "조향 보정 표가 없음", unreadable: "조향 보정 표를 읽지 못함", rigid: "조향 보정 표가 '유격 없음'으로 되어 있음" };
const attendedText = (w) => (w.attended ? ATTENDED_TEXT[`${w.file}:${w.key}`]?.(w) : undefined);
function warnedText(w) {
  const attended = attendedText(w);
  if (attended) return `${attended} — 경고 후 진행`;
  // user decision 2026-12-12: the lift test is not repeated per pallet -- another pallet's test runs warned
  if (w.file === "record" && w.key === "lift" && w.tested_pallet !== undefined) {
    return `승강 시험은 다른 팔레트로 함(시험 ${w.tested_pallet} · 이번 ${w.pallet ?? "—"}) — 경고 후 진행`;
  }
  if (w.file === "record" && w.key === "lift_by_time") return "승강 엔코더 없음 · 구동 시간으로 높이 추정(시작할 때 포크는 바닥) — 경고 후 진행";
  if (w.file === "steer_link") return `${LINK_OFF[w.key] ?? `조향 보정 표 ${w.key}`} · 보정 없이 조향(위치가 더 어긋날 수 있음) — 경고 후 진행`;
  if (w.file === "record") return `${REC_ITEM[w.key] ?? w.key} ${recordWhy(w.line)} — 경고 후 진행`;
  // plan 2026-12-11-fw-minimal-stops row 24: the board converts the lift heights with another calibration
  if (w.file === "board" && w.key === "vehicle_calibration") return "보정값 불일치: 승강 높이 신뢰 낮음 — 경고 후 진행";
  if (w.key === "steering_control.play_compensation") {  // the order sheet's fallback: the permit's outline is wider too
    const cm = Number(w.applied?.envelope_m) * 100;
    return `바퀴 유격 보상 미측정 — 임시 값 ${Number(w.applied?.half_rad).toFixed(3)} rad 사용${cm ? ` · 장애물 여유 ${cm.toFixed(0)} cm 로 넓힘` : ""}`;
  }
  return `${PRE_ITEM[`${w.file}:${w.key}`] ?? `${w.file} ${w.key}`} 미측정 — 공칭값 사용`;
}
const BYPASS_NOTE = { imu: " (기울기 감시 꺼짐)" };
// #27: the start's D435i reset -- what it found silent, what stayed silent and what that turned off; first of the rows
const CAMERA_STREAM = { g: "자이로", a: "가속도계", depth: "깊이", color: "컬러" };
function cameraNotice(c) {
  const names = (xs) => (xs ?? []).map((x) => CAMERA_STREAM[x] ?? x).join("·");
  if (c.camera_off) {
    return { cls: "blocked", text: `카메라 꺼짐 — 첫 표본 없음(${names(c.missing)}) · 재설정 1회 실패: ${c.why ?? "—"} · 인식 꺼짐 · IMU 없음(C7 막힘 — 우회하면 기울기 감시 없이)` };
  }
  const off = [c.imu_off ? "IMU 없음(C7 막힘 — 우회하면 기울기 감시 없이)" : null, c.recognition_off ? "인식 꺼짐" : null].filter(Boolean);
  const still = (c.still_missing ?? []).length ? ` — 아직 없음: ${names(c.still_missing)}` : " — 정상";
  return { cls: off.length ? "blocked" : "warn",
    text: `카메라 재설정 1회(첫 표본 없음: ${names(c.missing)})${still}${off.length ? ` · ${off.join(" · ")}` : ""}` };
}
export function preconditionRows(status, rejectText = (r) => r) {
  const pre = status && status.preconditions;
  if (!pre || typeof pre !== "object") return [];
  const out = [];
  if (pre.camera && typeof pre.camera === "object") out.push({ key: "camera", ...cameraNotice(pre.camera) });
  const passed = Array.isArray(pre.passed) ? pre.passed : [];
  if (passed.length) out.push({ key: "passed", cls: "pass", text: `조립 통과: ${passed.join(" · ")}` });
  // refusal bundle 2 (plan 2.2): an item the run goes on with on nominal values -- one row per key, not passed
  for (const w of Array.isArray(pre.warned) ? pre.warned : []) {
    out.push({ key: `warned:${w.file}:${w.key}`, cls: "warn",
      text: w.file === "record" || w.file === "steer_link" || attendedText(w) ? `경고 — ${w.precondition} ${warnedText(w)}`
        : (w.file === "board" && w.key === "vehicle_calibration") || w.key === "steering_control.play_compensation" ? `경고 — ${w.precondition} ${warnedText(w)}`
        : `경고 — 공칭값: ${w.precondition} ${PRE_ITEM[`${w.file}:${w.key}`] ?? `${w.file} ${w.key}`} 미측정` });
  }
  for (const r of Array.isArray(pre.runtime) ? pre.runtime : []) {
    const label = `${r.id} ${RUNTIME_LABELS[r.item] ?? r.item}`;
    const key = `${r.id}:${r.item}`;
    if (r.state === "note") {
      out.push({ key, cls: "note", text: r.why ? `${label} · 최근 거부: ${rejectText(r.why)}` : `${label} · 거부 없음` });
    } else if (r.state === "bypassed") {
      out.push({ key, cls: "bypassed", text: `우회 중: ${label}${BYPASS_NOTE[r.item] ?? ""}` });
    } else if (r.state === "pass") {
      out.push({ key, cls: "pass", text: `${label} 통과` });
    } else {
      // anything else (blocked, or a state this console does not know) reads as blocked
      out.push({ key, cls: "blocked", text: `${label} 막힘${r.why ? ` · ${rejectText(r.why)}` : ""}` });
    }
  }
  return out;
}

// Bundle 5a (user 2026-12-06: a sparse scan is warned, not dropped): one warning row per sensor with an open sparse
// or empty episode (real_status scan.sparse). A sparse scan still clears and marks the grid but is not offered to SLAM;
// an empty one is no obstacle evidence, so a run of them ends in the layer's own stop. Runs on HIL too.
const pct = (v) => `${Math.round(Number(v) * 100)} %`;
export function scanSparseRows(status) {
  const sparse = status && status.scan && status.scan.sparse;
  if (!sparse || typeof sparse !== "object") return [];
  return Object.keys(sparse).sort().map((sensor) => {
    const s = sparse[sensor] || {};
    const text = s.reason === "empty_scan"
      ? `경고: ${sensor} 스캔 비어 있음 · 장애물 판정에 못 씀 (계속되면 정지)`
      : `경고: ${sensor} 스캔 성김 · 유효 빔 ${pct(s.fraction)} (최저 ${pct(s.min_fraction)}) · 장애물 판정에는 쓰고 SLAM 에는 안 넣음`;
    return { key: `sparse:${sensor}`, cls: "warn", text };
  });
}

// Bundle 5b (user 2026-12-06: no-return beams are cleared to 1.5 m): the policy's start warnings (an unmeasured mount,
// directions whose 0.25 m ring leaves the body), and per sensor a frame format that cannot mark a no-return (no clearing)
// or guard sectors closed by the newest scan (no finite return in them: their no-return beams stay unknown).
export function scanNoReturnRows(status) {
  const nr = status && status.scan && status.scan.no_return;
  if (!nr || typeof nr !== "object") return [];
  const out = [];
  const pol = nr.policy;
  if (pol && pol.mount_measured === false) {
    out.push({ key: "no_return:mount", cls: "warn",
               text: `경고: LiDAR 장착 위치 미측정 · 무반사 빔을 공칭 장착 기준으로 ${pol.clear_m} m 까지 빈 곳으로 지움` });
  }
  if (pol && Number(pol.ring_off_deg) > 0) {
    out.push({ key: "no_return:ring", cls: "warn", text: `경고: 무반사 지움 꺼진 방향 ${pol.ring_off_deg}° (센서 0.25 m 원이 차체 밖)` });
  }
  const sensors = nr.sensors && typeof nr.sensors === "object" ? nr.sensors : {};
  for (const sensor of Object.keys(sensors).sort()) {
    const s = sensors[sensor] || {};
    const closed = Array.isArray(s.closed) ? s.closed : [];
    if (closed.length && pol) {
      const span = (k) => `${pol.sector_base_deg + k * pol.sector_deg}–${pol.sector_base_deg + (k + 1) * pol.sector_deg}°`;
      out.push({ key: `no_return:closed:${sensor}`, cls: "warn",
                 text: `경고: ${sensor} 반환 없는 구역 ${closed.length} 개 (${closed.map(span).join(", ")}) · 그 방향 무반사는 모름으로 둠` });
    }
    if (s.mode && s.mode !== "nr1") {
      out.push({ key: `no_return:mode:${sensor}`, cls: "warn",
                 text: `경고: ${sensor} 무반사 표시 없는 스캔 형식(${s.mode}) · 빈 방향을 지우지 않음` });
    }
  }
  return out;
}

// U3c (plan 2.6): the six lines the operator checks before the pallet confirmation, or null when this run needs no
// per-pallet confirmation (register_serial is set only on the operating run without depth). The fourth shows the lift
// target and the sixth the C11 test pallet and mass from the record the assembly judged ("—" where it gave none).
export function palletConfirmTexts(status, registered = null) {
  if (!status || !Number.isInteger(status.register_serial)) return null;
  const load = (status.preconditions && status.preconditions.load) || {};
  // the approved values exactly as the record gives them -- a rounded mass or height is another limit (round 1 P2-1)
  const num = (v) => (Number.isFinite(v) ? String(v) : "—");
  return [
    "포크가 포켓 밖에 있음",
    "포켓 둘이 비어 있음",
    // 10b-1 (plan 5.3): the third line by the registration's stage (B, C; A as before)
    thirdLine(registered ? registered.stage : "A", registered ? registered.pallet : ""),
    // 17-a: a raised pick names its carry height (above lift_target_m) and the surface the pallet stands on
    Number.isFinite(load.carry_m) && Number(load.pick_surface_m) > 0
      ? `받침 ${num(load.pick_surface_m)} m 위 팔레트 · 운반 높이 ${num(load.carry_m)} m + 팔레트 높이까지 위 공간 비어 있음`
      : Number.isFinite(load.carry_m) && Number(load.drop_surface_m) > 0
      ? `${num(load.drop_surface_m)} m 받침에 놓음 · 운반 높이 ${num(load.carry_m)} m + 팔레트 높이까지 위 공간 비어 있음`
      : `승강 목표 ${num(load.lift_target_m)} m + 팔레트 높이까지 위 공간 비어 있음`,
    "빈 포크·승강 내림",
    `C11 에서 승인한 시험 팔레트 ${load.test_pallet ? String(load.test_pallet) : "—"}, 질량 ${num(load.pallet_mass_kg)} kg 이하`,
  ];
}

// U3c (plan 2.6): the operator_start request's fields. On a run without the per-pallet confirmation: {} (as before).
// Otherwise the registration this console made, still the vehicle's current one (same session, revision and
// register serial), as {pallet_id, targets_revision, register_serial}; null when there is none to confirm.
export function startFields(registered, status, targets = null) {
  if (!status) return null;
  if (!Number.isInteger(status.register_serial)) return {};
  if (!registered || registered.session_epoch !== status.session_epoch || !Number.isInteger(registered.serial)
    || registered.serial !== status.register_serial || registered.revision !== status.targets_revision) return null;
  // a newer list from either message (as submitRevision, Codex round 1 P3-1)
  if (targets && Number.isInteger(targets.targets_revision) && targets.targets_revision > registered.revision) return null;
  // the still span the six lines were ticked in (Codex round 2 P1): none while not still -- nothing to confirm
  if (!Number.isInteger(status.still_serial)) return null;
  const out = { pallet_id: registered.pallet, targets_revision: registered.revision, register_serial: registered.serial,
    still_serial: status.still_serial };
  // 10b-2 (Codex impl round 1 P1-2): a B confirmation names the geometry drawn on the map (b_confirm.key) and the
  // refused plan drawn with its area (b_preview); a B registration without drawn geometry has nothing to confirm
  const bc = status.b_confirm;
  if (bc && bc.pallet_id === registered.pallet && bc.register_serial === registered.serial) {
    if (typeof bc.key !== "string") return null;
    out.b_key = bc.key;
    if (bc.relook === true) out.relook = true; // c-relook 2.2: the shown relook moves are part of what is confirmed
    if (bc.goes_on === true) out.goes_on = true; // one press: the look, the insert and the rest of the job with it
    const p = status.b_preview;
    if (p && p.pallet_id === registered.pallet && typeof p.hash === "string") out.b_preview = p.hash;
  }
  return out;
}

// 10b-2: the B start's warnings and the shown no-ARM preview, on the existing start confirmation (no new step)
export function bStartText(status) {
  if (!status) return "";
  const parts = [];
  const w = Array.isArray(status.b_start_warnings) && status.b_confirm ? status.b_start_warnings : [];
  if (status.b_confirm && typeof status.b_confirm.refusal === "string") parts.push(`B 확인 불가: ${status.b_confirm.refusal}`);
  if (w.includes("slam_bound_unqualified")) parts.push("위치 오차 값이 현장 측정 전 계획값입니다");
  if (w.includes("mount_unmeasured")) parts.push("카메라 장착이 측정 전이라 모델 공칭값으로 인식합니다");
  // Codex 10b-2 impl round 4 P2: the stand moved back so the forks clear the placement range by the stopping reach
  const back = status.b_confirm && Number(status.b_confirm.stand_moved_back_m);
  if (back > 0) parts.push(`정지 지점을 ${Math.round(back * 1000)} mm 뒤로 옮겼습니다(정지 거리 여유)`);
  // c-relook 2.2: what the confirmation also allows -- the vehicle's own straight relook moves after B
  if (status.b_confirm && status.b_confirm.relook === true) {
    if (status.b_confirm.goes_on === true) parts.push("팔레트 앞에서 카메라로 다시 읽고, 바로 넣고 들어 내려놓을 자리까지 갑니다");
    parts.push("C 를 못 읽으면 차가 스스로 세 번까지 곧게(10–20 cm) 앞뒤로 움직여 다시 봅니다");
  }
  // 10b-3a-ii: a C registration's nominal fork budget and fit warnings -- shown, never blocking
  const cc = status.c_confirm;
  if (cc && Array.isArray(cc.warnings)) {
    const b = cc.budget || {};
    if (cc.warnings.includes("d7_budget")) {
      parts.push(Number.isFinite(b.need_m) && Number.isFinite(b.m_eff_m)
        ? `명목 오차 예산 초과: 필요 ${Math.round(b.need_m * 1000)} mm > 날 여유 ${Math.round(b.m_eff_m * 1000)} mm`
        : `명목 오차 예산을 계산하지 못했습니다(${(b.missing || []).join(", ")})`);
    }
    if (cc.warnings.includes("fork_fit_estimated")) parts.push("포켓 벽이 측정 전 추정값입니다");
    if (cc.warnings.includes("fork_config_unmeasured")) parts.push("포크 날 간격이 측정 전 공칭값(19 cm)입니다");
  }
  const p = status.b_preview;
  if (p && typeof p.hash === "string") {
    parts.push(`확인 영역 밖 새 경로 ${p.hash.slice(0, 8)} (${Array.isArray(p.poses) ? p.poses.length : 0} 점) · 확인하면 이 경로로 다시 제출됩니다`);
  }
  return parts.join(" · ");
}

// U3c: the start check's state line -- what the vehicle bound (pallet, register serial, the bypass region), or the
// plain "확인됨" on a run without the per-pallet confirmation.
export function startStateText(status) {
  if (!status || !status.operator_start) return "";
  const b = status.operator_start_binding;
  if (!b || !Array.isArray(b.region) || b.region.length !== 5) return "확인됨";
  const [x, y, len, wid, yaw] = b.region.map(Number);
  return `확인됨 · ${b.pallet_id} · 등록 #${b.register_serial} · 영역 중심 (${x.toFixed(2)}, ${y.toFixed(2)}) m`
    + ` · ${len.toFixed(2)}×${wid.toFixed(2)} m · ${((yaw * 180) / Math.PI).toFixed(1)}°`;
}

// U3c (Codex round 1 P1-2): the region the confirmation would bind, shown before the six lines are ticked -- the
// vehicle's own d5_region of this console's registration (real_status.register_region), or null when the status's
// region is not of that registration (another serial, revision or pallet).
export function confirmRegion(registered, status, targets = null) {
  const r = status && status.register_region;
  if (!r || !registered || !Array.isArray(r.region) || r.region.length !== 5) return null;
  if (registered.session_epoch !== status.session_epoch || r.register_serial !== registered.serial
    || r.targets_revision !== registered.revision || r.pallet_id !== registered.pallet) return null;
  // the list moved on since (a pose correction, Codex round 2 P2-1; the targets message first, round 3 P3): that
  // region is no longer the one bound
  if (status.targets_revision !== registered.revision) return null;
  if (targets && Number.isInteger(targets.targets_revision) && targets.targets_revision > registered.revision) return null;
  // a relocalization open: the place is not known, nothing to check yet (Codex round 3 P2)
  if (Number.isInteger(status.relocalize_generation)) return null;
  // not standing: nothing the eyes can check yet (Codex round 5 P3)
  if (!Number.isInteger(status.still_serial)) return null;
  return r.region.map(Number);
}

export function regionText(region, kind = null) {
  if (!region) return "";
  const [x, y, len, wid, yaw] = region;
  // 10b-3a-ii: a C registration's rectangle is its frozen C region (the pallet, its pose error and the grid's margin)
  const what = kind === "c_region" ? "팔레트 + 자세 오차 + 격자 여유" : "팔레트 + 띠";
  return `확인할 영역(${what}, 지도에 주황 점선) · 중심 (${x.toFixed(2)}, ${y.toFixed(2)}) m · `
    + `${len.toFixed(2)}×${wid.toFixed(2)} m · ${((yaw * 180) / Math.PI).toFixed(1)}°`;
}

// What the six ticks are bound to (Codex round 1 P1-1, round 2 P1): the session, the lease, the registration
// (pallet, pose, revision, serial), the relocalization generation, the still span and the six lines -- any change
// unticks them.
export function checksKey(status, generations, registered, texts) {
  if (!status || !texts || !registered) return "";
  return JSON.stringify([status.session_epoch, generations ? generations.lease_id : null, registered.pallet,
    registered.pose, registered.revision, registered.serial, status.register_serial,
    status.relocalize_generation ?? null, status.still_serial ?? null, texts,  // a move unticks (round 2 P1)
    status.b_confirm?.key ?? null, status.b_preview?.hash ?? null]);  // 10b-2: a new B geometry or preview unticks
}

// Why the six lines are not shown now (Codex round 4 P3): the registration kept, only the moment not right -- or
// the registration itself is missing or old. Empty when they are shown.
export function confirmWaitText(registered, status, targets = null) {
  if (!status || !Number.isInteger(status.register_serial)) return "";
  if (Number.isInteger(status.relocalize_generation)) return "재위치가 끝나면 확인할 영역과 여섯 항목이 나옵니다";
  if (!Number.isInteger(status.still_serial)) return "차가 서면 확인할 영역과 여섯 항목이 나옵니다";
  if (confirmRegion(registered, status, targets)) return "";
  return "팔레트를 (다시) 등록하면 확인할 영역과 여섯 항목이 나옵니다";
}

// PR-c2 (transport plan PR-c, Ay-7): the transport mode on one line -- the full transport is the default, S10 is the
// operator's --stop-at-lift. Empty when the status names none.
const MODE_TEXT = { full: "전체 운반 (내려놓고 출발 자리로 복귀)", s10: "S10 (운반 높이에서 멈춤)" };
export function modeLine(status) {
  const m = status && status.transport_mode;
  return MODE_TEXT[m] ? `운반 모드: ${MODE_TEXT[m]}` : "";
}

// PR-c2 (Ay-8): the operator request names the physical condition being confirmed; lifted also the mode.
const REQUEST_TEXT = {
  lifted: "팔레트가 포크 위에 올라 바닥에서 떨어졌는지 확인",
  settled: "팔레트가 내려놓을 자리 바닥에 완전히 닿았는지 확인",
  withdrawn: "포크가 팔레트에서 완전히 빠졌는지 확인",
  overhang: "팔레트가 받침 밖으로 나갑니다 · 그대로 내려도 되는지 확인",
  way_clear: "차 뒤로 1 m 안이 비어 있는지 확인 · 누르면 포크를 이어서 뺍니다",
};
// A lift without its encoder that ended its lowering early (HIL 1166799): how far above the put-down surface the count
// still has the forks while ``settled`` is asked; null with an encoder or for another question.
export function settledLeft(status) {
  const req = status?.operator_request;
  const h = status?.lift_estimate?.height_m;
  if (req?.kind !== "settled" || !Number.isFinite(h)) return null;
  return h - (Number(req.drop_surface_m) || 0);
}
export const LEFT_ASK_AGAIN_M = 0.03; // lead 2026-12-23: over this a first "confirm" asks once more, never refuses
export function askAgainText(status) {
  const left = settledLeft(status);
  return left !== null && left > LEFT_ASK_AGAIN_M
    ? `아직 약 ${Math.round(left * 100)} cm 떠 있는 것으로 셉니다 · 포크와 팔레트를 다시 보고, 다 내려왔으면 확인을 한 번 더 누르세요` : null;
}

export function requestText(status) {
  const left = settledLeft(status);
  return requestLine(status) + (left !== null && left >= 0.01 ? ` · 추정 ${Math.round(left * 100)} cm 남음` : "");
}

function requestLine(status) {
  const req = status && status.operator_request;
  if (!req || !req.kind) return "";
  const text = REQUEST_TEXT[req.kind];
  if (!text) return String(req.kind);
  if (req.kind === "overhang") return `팔레트가 받침 밖으로 ${Math.round(Number(req.overhang_m) * 100)} cm 나갑니다 · 그대로 내려도 되는지 확인`;
  // raised drop 4: the pallet touches the support before the blades are free of its pockets
  if (req.kind === "settled" && Number(req.drop_surface_m) > 0) {
    return `팔레트가 받침에 닿고, 포크와 팔레트 사이가 벌어졌는지 확인${req.lift_steps ? " · 아니면 1 cm 씩 맞추세요" : ""}`;
  }
  if (req.kind === "withdrawn" && Number(req.drop_surface_m) > 0) {
    return `${req.tips_over ? "포크 끝이 아직 받침 위에 있을 수 있습니다 · " : ""}포크가 팔레트와 받침에서 완전히 빠졌는지 확인 · 누르면 포크가 바닥으로 내려갑니다`;
  }
  if (req.kind !== "lifted") return text;
  const m = MODE_TEXT[status.transport_mode];
  // 17-a: a pick from a raised surface asks whether the pallet left the support (conveyor), not the floor
  const t = Number(req.pick_surface_m) > 0 ? "팔레트가 포크 위에 올라 받침(컨베이어)에서 떨어졌는지 확인" : text;
  const low = Number.isFinite(req.drop_room_m) ? ` · 덜 올라와 내려놓을 받침 위로 ${(Number(req.drop_room_m) * 100).toFixed(1)} cm 만 남습니다` : "";
  return (m ? `${t} · ${m}` : t) + low;
}

// Raised drop 4, a lift without its encoder: the forks moved a centimetre at a time while ``settled`` is asked.
export const LIFT_STEPS = [["lift_down", "1 cm 더 내리기"], ["lift_up", "1 cm 올리기"]];
export const liftSteps = (status) => (status?.operator_request?.lift_steps === true ? LIFT_STEPS : []);

// PR-c2 (Cx-P2-4): the run's live warnings, the zero cap holding now and a record close under way -- orange rows
// beside the preconditions, never blocking.
const startsAfter = (w) => Number(w.starts_after_s) > 0 ? ` (화면에 나온 지 ${Math.round(Number(w.starts_after_s))}초 뒤 출발)` : "";
export const reverseText = (w) => (Number(w.reverse_after_m) >= 0.01
  ? `${Number(w.reverse_after_m).toFixed(2)} m 앞으로 간 뒤 ${Number(w.reverse_m).toFixed(2)} m 후진하고 들어갑니다 — 뒤쪽을 비우세요${startsAfter(w)}, 지도에 점선 표시`
  : `먼저 ${Number(w.reverse_m).toFixed(2)} m 후진하고 들어갑니다 — 뒤쪽을 비우세요${startsAfter(w)}, 지도에 점선 표시`);
// The running approach's reverse, from its adopted path: the warnings' list keeps the last few only.
// Mock day 30125: the stage's live plan failed and the truck stands while it is asked again (display only). The drop
// cannot be moved during the run, so the advice is to stop the job first (Codex PR-1027 round 1 P3).
export function liveSearchText(status) {
  const ls = status?.live_search;
  if (!ls) return "";
  const s = `${Math.round(Number(ls.since_s))}초째`;
  return ls.phase === "transport"
    ? ["내려놓을 자리로 가는 길을 찾는 중", s, "차는 서 있습니다", "오래 걸리면 작업을 멈추고 내려놓을 자리를 벽에서 띄워 다시 놓으세요"].join(" · ")
    : [`${ls.phase === "return_home" ? "출발 자리로 돌아가는" : "다음"} 길을 찾는 중`, s, "차는 서 있습니다"].join(" · ");
}

export function reverseNow(status) {
  const v = status?.case_a_view;
  return status?.mission?.phase === "approach" && v?.reverse && !v.replanned_since && v.mission_id === status.mission.mission_id
    ? reverseText(v.reverse) : null;
}
const WARN_TEXT = {
  duration_capped: (w) => `실행 시간이 1 시간으로 잘렸습니다 (계산 ${Math.round(w.computed_s)} s → ${Math.round(w.applied_s)} s)`,
  run_time_short: (w) => `남은 실행 시간 ${Math.floor(Number(w.remaining_s))} s · 예상 ${Math.round(w.budget_s)} s 보다 짧습니다 · 시작한 작업은 끝까지 하고 꺼집니다`,
  operator_wait_lift_sank: (w) => `기다리는 동안 포크가 ${Math.round(Number(w.sank_m) * 1000)} mm 내려갔습니다 · 이어가면 먼저 올립니다`,
  insert_end_not_fitting: (w) => `포크가 포켓 벽에 닿은 것으로 계산됩니다 (옆 ${Math.round(Math.abs(Number(w.offset_m)) * 1000)} mm) · 그대로 듭니다`,
  kept_for_person: () => "저절로 풀리지 않아 작업을 둔 채 서 있습니다 · 살펴보고 이어가기를 누르세요",
  operator_wait_lift_not_restored: () => "내려간 포크를 원래 높이까지 올리지 못했습니다 · 작업은 계속합니다",
  loop_slow: (w) => `컴퓨터가 느려졌습니다 · 최근 ${Math.round(Number(w.window_s))}초에 ${Number(w.count)}번`,
  wheel_off: (w) => `바퀴가 시킨 속도보다 ${Math.abs(Math.round(Number(w.off_mps) * 100))} cm/s ${Number(w.off_mps) < 0 ? "느리게" : "빠르게"} 돌고 있습니다 · 계속 갑니다`,
  waits_for_scans: () => "라이다가 끊겼습니다 · 돌아오면 주변과 위치를 새로 보고 스스로 다시 갑니다",
  imu_watch_off: () => "기울기 센서 값이 오지 않아 기울기 감시 없이 갑니다 · 차가 기울어도 스스로 서지 않습니다",
  board_let_go: (w) => String(w.why).endsWith("imu_late") ? "기울기 센서 값이 잠깐 오지 않아 섰습니다 · 다시 준비되면 이어서 갑니다"
    : w.why === "board_late" ? "보드가 잠깐 늦어 섰습니다 · 라이다로 자리를 맞추고 이어서 갑니다" : "명령이 끊겨 보드가 차를 세웠습니다 · 다시 준비되면 이어서 갑니다",
  play_side_unknown: () => "바퀴 유격이 어느 쪽에 닿았는지 놓쳤습니다 · 유격 보상 없이 계속 들어갑니다",
  arm_retry: (w) => `출발 조건을 다시 확인하고 있습니다 (최대 ${Math.round(Number(w.limit_s))}초)`,
  placement_check_failed: () => "놓은 자리를 미리 확인하지 못했습니다 · 시작은 할 수 있습니다",
  withdraw_plan_blocked: (w) => `내려놓은 뒤 포크를 뺄 길이나 내려놓을 자리가 막혔습니다${byPallet(w)} · 다시 확인합니다`,
  withdraw_blocked: (w) => `포크 빼기 경로가 막혔습니다${byPallet(w)} · 포크가 물린 채라 현장 복구 절차로 마칩니다`,
  put_down_gone: (w) => (w.why === "no_more_on_site" ? "팔레트는 이것 하나라서" : "카메라가 읽은 팔레트와 자리가 겹쳐서")
    + " 전에 내려놓은 것으로 기억하던 자리는 비었다고 보고 갑니다",
  put_down_moved: (w) => `내려놓은 팔레트의 지도 자리가 위치 보정으로 ${Math.round(Number(w.moved_m) * 100)} cm·${Number(w.moved_deg).toFixed(1)}° 옮겨졌습니다 · 다음 작업 전에 지도에서 확인하세요`,
  loaded_stop_over_model: () => "적재 정지 거리가 모델보다 깁니다 (기록됨)",
  // 17-a (docs/plans/2026-12-08-real-raised-surface-17a.md): a raised pick is tried with what is not yet proven named
  raised_surface_real: (w) => `${[Number(w.pick_m) > 0 ? `받침 ${Number(w.pick_m).toFixed(2)} m 위 팔레트` : "", Number(w.drop_m) > 0 ? `${Number(w.drop_m).toFixed(2)} m 받침에 놓음` : ""].filter(Boolean).join(" · ")} · 운반 높이 ${Number(w.carry_command_m).toFixed(2)} m · 미검증: ${(w.unproven ?? []).map((u) => RAISED_UNPROVEN[u] ?? u).join(", ")}`,
  insert_clearance_unmeasured: () => "받침 위 포켓 여유는 측정하지 않고 넣습니다 (기록됨)",
  // refusal bundle 2 (plan 4): the start and placement allowance
  case_a_path: (w) => (w.reasons ?? []).map((r) => (r.endsWith("_outside_corridor")
    ? `승인 통로 밖 경로 ${Math.round(Number(w.max_off_m) * 100)} cm — 스캔 커버리지 미확인, 지도에 표시`
    : reverseText(w))).join(" · "),
  placements_unreadable: () => "저장해 둔 배치를 읽지 못했습니다 · 지도에 다시 놓으면 됩니다",
  platforms_unreadable: () => "지도에 그린 플랫폼을 읽지 못했습니다 · 전에 읽은 것만 피해 갑니다. 지도에서 다시 그려 주세요",
  placements_not_saved: () => "놓은 자리를 저장하지 못했습니다 · 이번 실행에는 그대로 쓰고, 다음 실행에는 다시 놓아야 합니다",
  case_a_placement: (w) => `팔레트가 승인 배치에서 ${Math.round(Number(w.d_m) * 100)} cm·${Number(w.yaw_deg).toFixed(1)}° 벗어남`,
  gap_correction_far: (w) => `잰 틈으로 팔레트를 ${Math.round(Number(w.moved_m) * 1000)} mm 옮겼습니다 (보통 ${Math.round(Number(w.of_m) * 1000)} mm 안) · 잰 값을 확인하세요`,
  start_off_tape: (w) => `출발점에서 ${Math.round(Number(w.start_m) * 100)} cm·${Number(w.start_deg).toFixed(1)}° 벗어남`,
  // hardware-day review 18: B / C's own start (B's observe stand, C's handoff stand) past its tolerance goes on
  start_off_mission: (w) => `${w.case} 출발 자세에서 ${(Number(w.start_m) * 100).toFixed(1)} cm·${Number(w.start_deg).toFixed(1)}° 벗어남 (허용 ${(Number(w.tol_m) * 100).toFixed(0)} cm·${Number(w.tol_deg).toFixed(1)}°) · 계속 진행`,
  slam_map_differs: (w) => {
    const share = /shows ([0-9.]+) of/.exec(String(w.detail ?? ""))?.[1];
    return `불러온 지도에 저장한 지도의 벽이 ${share ? `${(Number(share) * 100).toFixed(1)} % 보임` : "일부만 보임"} · 계속 진행`;
  },
  not_at_plan_start: () => "계획 뒤 차가 움직임 — 다시 제출",
  precondition_unmeasured: (w) => warnedText(w),
  lift_timed_unreadable: () => "승강 속도표(lift_timed.yaml)를 읽지 못했습니다 · 엔코더가 없으면 포크를 올리지 못합니다",
  lift_drive_short: (w) => (Number(w.goal_m) > 0 ? "올리기가 일찍 멈췄습니다 · 팔레트가 떨어졌는지 눈으로 보세요"
    : "하강이 일찍 멈췄습니다 · 포크가 빠질 만큼 내려갔는지 눈으로 보세요"),
  layer_inside_free_unconfirmed: (w) => `차체 안 비우기 미승인 (${(w.states ?? []).map((s) => {
    const why = w.reasons?.[s];  // an approval the board of now cannot use names its key (binding:boot_id, ...)
    return why && why !== "no_approval" ? `${s}: ${why}` : s;
  }).join(", ")}) · 귀환이 장애물 처리로 설 수 있습니다 (마치는 방법은 세션 종료 판정이 안내합니다)`,
  // #23 C2: on the real core a missing progress or an overrun tracking time in transport / return_home goes on
  progress_stalled: (w, n) => `${PHASE_TEXT[w.phase] ?? w.phase} 진척 없음 ${Math.round(Number(w.stalled_s))} s · 남은 거리 ${Number(w.remaining_m).toFixed(1)} m · 계속 진행 (이번 임무 ${n}회)`,
  // docs/plans/2026-12-18-swing-creep.md: a halved creep the wheels did not follow for 2 s -- that leg goes at its creep
  // docs/plans/2026-12-19-cusp-presteer.md: a new transport / return leg stood to steer first (option, off by default)
  cusp_presteer: (w) => `${PHASE_TEXT[w.phase] ?? w.phase} ${Number(w.leg) + 1}번째 구간 ` + ({
    install: "출발 전에 서서 조향을 맞춥니다",
    steered: `조향을 맞추고 출발합니다 (${Number(w.elapsed_s).toFixed(1)} s)`,
    timeout: "10 s 안에 조향이 맞지 않아 지금 조향으로 출발합니다 · 계속 진행",
    ended: "조향 맞추기를 그만둡니다 (경로가 바뀜)",
  }[w.status] ?? w.status),
  return_not_found_yet: () => "돌아가는 길을 아직 못 찾았습니다 · 팔레트는 내려놓고, 그 자리에서 계속 찾습니다",
  leg_search_goes_on: (w) => `${PHASE_TEXT[w.phase] ?? w.phase} 길을 ${w.tries}번 찾았으나 아직 없습니다 (${w.status}) · 선 채로 계속 찾는 중 · 길이 막혔으면 치우고, 그만두려면 정지를 누르세요`,
  swing_creep_stalled: (w) => `${PHASE_TEXT[w.phase] ?? w.phase} 조향하는 동안 줄인 속도로 바퀴가 2 s 움직이지 않아 이 구간은 원래 속도로 갑니다 · 계속 진행`,
  tracking_slow: (w, n) => `${PHASE_TEXT[w.phase] ?? w.phase} 예상 시간 초과 ${Math.round(Number(w.elapsed_s))} s / ${Math.round(Number(w.limit_s))} s · 계속 진행 (이번 임무 ${n}회)`,
  // 8.1 follow-up (docs/plans/2026-12-07-real-blocked-replan.md D5-D6): an occupied cell held the transport / return 1 s
  obstacle_replan: (w) => (w.stage === "asked"
    ? `${PHASE_TEXT[w.phase] ?? w.phase} ${w.why === "unknown" ? "아직 보지 못한 곳 앞에서" : "장애물로"} 1 s 멈춤 · 우회 경로를 다시 계획합니다 (${w.count}번째)`
    : w.installed
      ? `${PHASE_TEXT[w.phase] ?? w.phase} ${w.short_move ? `${w.short_move[0] > 0 ? "앞으로" : "뒤로"} ${Math.round(w.short_move[2] * 100)} cm 움직인 뒤 다시 갑니다` : "우회 경로로 바꿨습니다"} (${Number(w.length_m).toFixed(1)} m)`
      : `${PHASE_TEXT[w.phase] ?? w.phase} 우회 경로 없음 (${BLOCKED_STATUS[w.status] ?? w.status})${blockedWhy(w)} · 장애물이 치워지기를 기다립니다`),
  // lead 2026-12-18: a stop replan's way that starts in reverse -- shown only, no wait or confirmation
  stop_replan_reverse: (w) => `${PHASE_TEXT[w.phase] ?? w.phase} 다시 계획한 길로 후진으로 다시 출발합니다 (${Number(w.reverse_m).toFixed(2)} m)`,
  prepare_no_way: (w) => `출발 전 계획에서 길이 없던 곳: ${(w.ways ?? []).map((x) => `${WAY_TEXT[String(x.stage).replace(/_permit$/, "")] ?? x.stage} ${x.status}${x.clearance_m == null ? "" : ` (여유 ${Number(x.clearance_m).toFixed(2)} m)`}${x.near ? " · 가까운 표시로 다시 짠 계획" : ""}`).join(", ")}`,
  insert_margin_unknown: () => "포켓 여유를 알 수 없어 포크가 옆으로 어긋나도 멈추지 않습니다 · 들어갈 때 지켜봐 주세요",
  obstacle_replans_spent: (w) => `${PHASE_TEXT[w.phase] ?? w.phase} 우회 경로를 ${w.used}번 찾았지만 없습니다${blockedWhy(w)} · 간격을 늘려 계속 찾습니다 · ${blockedEnd(w.phase)}`,
  other_pallet_close: (w) => `다른 팔레트 ${(w.pallets ?? []).join(", ")} 가까이 지나는 경로입니다 · 계속 진행`,
  platform_unseen_side: () => "플랫폼의 재지 못한 변을 넉넉히 피하는 길이 없어 잰 크기만 피해서 갑니다 · 계속 진행",
  obstacle_at_goal: (w) => `${PHASE_TEXT[w.phase] ?? w.phase} 목표 바로 앞이 막혔습니다 (남은 ${Number(w.remaining_m).toFixed(2)} m) · ${blockedEnd(w.phase)}`,
  // refusal bundle 1 (plan 2.2-2.5): what a SLAM refusal leaves to the operator -- the refusal itself is unchanged
  slam_not_localized: () => "출발점에서 위치를 찾지 못했습니다 · 이 세션은 자율 불가 · 세션을 끝내고 차를 출발점에 놓은 뒤 다시 시작",
  slam_hold_too_long: (w) => `SLAM 없이 ${Number(w.travel_m).toFixed(2)} m 이동 (한도 ${Number(w.limit_m).toFixed(2)} m) · 위치 다시 잡기가 필요합니다`,
  seed_moved: () => "차가 움직여 선언 무효 · 멈춘 뒤 테이프 출발점 위인지 확인하고 다시 선언",
  relocalize_moved: () => "정지 확인이 끊겨 선언 무효 · 차가 테이프 출발점 위에 서 있는지 확인하고 다시 선언",
};
const PHASE_TEXT = { observe: "팔레트 앞으로 이동", approach: "팔레트 접근", insert: "포크 넣기", transport: "운반", return_home: "귀환" };
const WAY_TEXT = { approach_search: "팔레트 앞까지", approach_straight: "팔레트 앞 직선", insert: "포크 넣기", extract: "포크 빼기", transport_search: "내릴 곳 앞까지",
  transport_straight: "내릴 곳 직선", withdraw: "내려놓고 빠져나오기", return_home: "귀환" };
const RAISED_UNPROVEN = { d5_floor_based: "D5 포켓 추적은 바닥 기준", no_s9a_tip_test: "S9a 끝단 시험 없음",
  conveyor_sweep_assumed: "받침 아래 빈 공간 가정", lift_rate_above_board: "승강 속도가 보드 한도 초과" };
const BLOCKED_STATUS = { same_path: "같은 경로", no_path: "경로 없음", timeout: "계획 시간 초과",
  dropped: "계획 중 차 움직임", superseded: "정지 재계획으로 넘김", invalid_start: "선 자리가 장애물에 너무 가까움" };
// docs/plans/2026-12-11-real-blocked-escape.md section 9: how far back the plan looked and the cell in the way (map, m)
// A plan's obstacle by its name: the job's own two supports, the ones earlier jobs left, else a pallet.
export const isSupport = (name) => /^support-\d+$|^(pallet|drop)_support$/.test(String(name));
const byPallet = (w) => {
  const names = w.blocking_pallets ?? [];
  const pallets = names.filter((n) => !isSupport(n));
  return [pallets.length ? ` · 다른 팔레트 ${pallets.join(", ")} 가 길을 막습니다` : "", pallets.length < names.length ? " · 받침이 길을 막습니다" : ""].join("");
};
const blockedWhy = (w) => {
  if (w.blocking_pallets?.length) return byPallet(w);
  const m = (v) => Number(v).toFixed(2);
  const cell = Array.isArray(w.cell_xy) ? `막는 칸 (${m(w.cell_xy[0])}, ${m(w.cell_xy[1])})` : null;
  if (w.backoff_status === "unmet:no_advice" && w.backoff_limit_m != null) {
    const at = w.backoff_blocked === "here" ? " · 선 자리에서 이미 닿아 있음"
      : w.backoff_blocked === "behind" ? ` · 뒤로 ${m(w.backoff_blocked_at_m)} m 에서 막힘` : "";
    return ` · 뒤로 ${m(w.backoff_limit_m)} m 안에 빠질 자리가 없습니다${at}${cell ? ` · ${cell}` : ""}`;
  }
  if (w.backoff_status === "unmet:clipped" && w.backoff_need_m != null) {
    return ` · 뒤로 ${m(w.backoff_need_m)} m 에 자리가 나지만 더 물러설 여유가 모자랍니다`;
  }
  if (w.backoff_tried_m != null) {
    const why = String(w.backoff_status).slice("unmet:search_".length);
    return ` · 뒤로 ${m(w.backoff_tried_m)} m 물러선 자리에서 귀환 경로를 찾지 못했습니다 (${BLOCKED_STATUS[why] ?? why})`;
  }
  return cell ? ` · ${cell}` : "";
};
// D5: what is left while the truck stands on the hold. The run's time does not end a transport under way (map placement
// D7), so the operator ends the run: a return is then judged by #23 C3 (teleop finish or the field recovery, Codex impl
// r1 P2-5), a transport goes to the field recovery
const blockedEnd = (phase) => (phase === "return_home"
  ? "장애물이 치워지면 이어 갑니다 · 치울 수 없으면 운영을 끝내세요. 원격조종 마무리 여부는 끝난 뒤 판정이 안내합니다"
  : "장애물이 치워지면 이어 갑니다 · 치울 수 없으면 운영을 끝내고 현장 복구 절차로 마칩니다");
// #23 (Codex plan r3 P3): these repeat through a stalled leg -- one row each, the latest, with the mission's count
const LATEST_ONLY = new Set(["progress_stalled", "tracking_slow", "obstacle_replan", "stop_replan_reverse"]);
const THIS_MISSION = new Set([...LATEST_ONLY, "obstacle_replans_spent"]);  // it names a place: an earlier mission's is not this one's
// docs/plans/2026-12-17-lift-by-drive-time.md 4: the fork height without the lift's encoder -- an estimate, never shown as
// a measured height; a raised pick says when the pocket's room is smaller than the error.
export function liftEstimateText(e) {
  if (!e || !Number.isFinite(e.height_m)) return "";
  const cm = (v) => (Number(v) * 100).toFixed(1);
  const parts = [`높이 추정 약 ${cm(e.height_m)} cm(${e.source === "camera" ? "카메라" : "구동 시간"}) · 오차 ±${cm(e.error_m)} cm`];
  if (e.lost) parts.push("엔코더가 끊겨 마지막으로 잰 높이에서 이어 셉니다");
  if (e.uncertain) parts.push("보드 상태를 잠깐 못 받아 더 어긋났을 수 있습니다");
  if (e.duty_differs) parts.push("속도를 잴 때와 다른 힘으로 돌렸습니다");
  if (e.raised) {
    parts.push(Number(e.raised.error_m) > Number(e.raised.room_m)
      ? `높은 면: 오차 약 ${cm(e.raised.error_m)} cm 가 구멍 여유 ${cm(e.raised.room_m)} cm 보다 커서 포크가 부딪칠 수 있습니다`
      : "높은 면: 추정 높이라 어긋날 수 있습니다");
  }
  return parts.join(" · ");
}

// the side of the truck the cells that hold it are on (real_loop._note_held_side)
const HELD_SIDE = { front: "앞이", front_left: "왼쪽 앞이", front_right: "오른쪽 앞이", rear: "뒤가", rear_left: "왼쪽 뒤가", rear_right: "오른쪽 뒤가" };

export function runWarningRows(status) {
  if (!status) return [];
  const rows = [];
  const list = Array.isArray(status.warnings) ? status.warnings : [];
  // the two repeating kinds of this mission only (the rows are the session's last few; Codex #23 impl round 1 P3)
  const mid = status.mission?.mission_id;
  const mine = (w) => !THIS_MISSION.has(w.kind) || (mid != null && w.mission_id === mid);
  const last = new Map(list.map((w, i) => [w, i]).filter(([w]) => mine(w)).map(([w, i]) => [w.kind, i]));
  const counts = status.warning_counts ?? {};
  list.forEach((w, i) => {
    if (w.kind === "placement_check_failed" && w.rev !== status.placement?.rev) return; // of a placing before this one
    if (!mine(w) || (LATEST_ONLY.has(w.kind) && last.get(w.kind) !== i)) return;
    if (w.kind === "stop_replan_reverse" && w.phase !== status.mission?.phase) return; // its stage is over (Codex r2)
    const f = WARN_TEXT[w.kind];
    // a kind can repeat (one row per precondition key, per pallet): the key carries what tells them apart
    const k = w.kind === "precondition_unmeasured" ? `${w.kind}:${w.file}:${w.key}`
      : w.kind === "case_a_placement" ? `${w.kind}:${w.pallet_id}` : w.kind;
    rows.push({ key: k, cls: "note", text: f ? f(w, counts[w.kind] ?? 1) : `경고: ${w.kind}` });
  });
  const back = reverseNow(status);
  if (back && !rows.some((r) => r.text.includes(back))) rows.push({ key: "reverse", cls: "note", text: back });
  const le = liftEstimateText(status.lift_estimate);
  if (le) rows.push({ key: "lift_estimate", cls: "note", text: le });
  const p = status.prepare_wait;
  if (p) {
    const what = p.on === "scans" ? "라이다가 끊겼다가 다시 이어지기를 기다립니다. 그때까지 차는 서 있습니다" : p.no_way?.narrow ? "좁은 통로에서 팔레트 앞으로 가는 길을 못 찾아 다시 찾습니다. 그때까지 차는 서 있습니다" : p.no_way ? "팔레트 앞으로 가는 길이 막혀 있습니다. 치우면 스스로 다시 가고, 그때까지 차는 서 있습니다" : p.on === "planning_grid" ? "현재 위치 보정으로 만든 장애물 지도를 기다립니다" : "경로 계산 중입니다. 끝나면 출발하고, 그때까지 차는 서 있습니다";
    const dropped = p.dropped > 0 ? ` · 위치 보정이 바뀌어 버린 계획 ${p.dropped}건` : "";
    rows.push({ key: "prepare_wait", cls: "note", text: `출발 준비 중 ${Math.round(Number(p.since_s))} s · ${what}${dropped}` });
  }
  const d = status.plan_wait;  // the truck stands for a plan (docs/plans/2026-12-17-standing-detour-second-try.md)
  if (d) {
    const limit = d.limit_s != null ? ` / 최대 ${Math.round(Number(d.limit_s))} s` : "";
    rows.push({ key: "plan_wait", cls: "note",
      text: `${PHASE_TEXT[d.phase] ?? "다음"} ${d.detour ? "우회 경로를 찾는 중" : "경로를 계산하는 중"} ${Math.round(Number(d.since_s))} s${limit} · 그동안 차는 서 있습니다` });
  }
  const lsText = liveSearchText(status);  // mock day 30125: the stage's live plan failed and is asked again
  if (lsText) rows.push({ key: "live_search", cls: "note", text: lsText });
  const w = status.slam_wait;  // the SLAM's answers stopped: up to 5 s at rest (lead 2026-12-17)
  if (w) rows.push({ key: "slam_wait", cls: "note",
    text: `위치 계산을 기다리는 중 ${Math.round(Number(w.since_s))} s / ${Math.round(Number(w.limit_s))} s · 그동안 차는 서 있습니다` });
  const lw = status.layer_wait;  // the obstacle map is late: at rest up to 10 s (lead 2026-12-18)
  if (lw) rows.push({ key: "layer_wait", cls: "note",
    text: `${lw.scans ? "장애물 지도 계산을 기다리는 중" : "라이다 스캔을 기다리는 중"} ${Math.round(Number(lw.since_s))} s / ${Math.round(Number(lw.limit_s))} s · 그동안 차는 서 있습니다` });
  const h = lw ? null : status.slow_hold;  // the program itself was slow: at rest until it sees anew (lead 2026-12-17)
  if (h?.why === "new_pose") rows.push({ key: "slow_hold", cls: "note",
    text: `라이다는 돌아왔고 차의 위치를 다시 찾고 있습니다 ${Math.round(Number(h.since_s))} s · 나오면 스스로 다시 갑니다` });
  else if (h?.why === "new_scans") rows.push({ key: "slow_hold", cls: "note",
    text: `라이다가 끊겨 기다립니다 ${Math.round(Number(h.since_s))} s · 돌아오면 스스로 다시 갑니다. 오래 가면 라이다 전원과 선을 봐 주세요` });
  else if (h) rows.push({ key: "slow_hold", cls: "note",
    text: `${h.why === "wheels_stand" ? "두 바퀴가 돌지 않아 잠깐 섰습니다" : h.rearming ? "명령이 끊겨 차가 스스로 섰습니다" : "컴퓨터가 느려 잠깐 섰습니다"} ${Math.round(Number(h.since_s))} s / ${Math.round(Number(h.limit_s))} s · ${h.rearming ? "다시 준비해" : "위치를 다시 확인하면"} 이어서 갑니다` });
  const b = status.blocked_wait;  // an occupied way ahead before the mission ends on it (lead 2026-12-17)
  if (b) rows.push({ key: "blocked_wait", cls: "note",
    text: `${PHASE_TEXT[b.phase] ?? b.phase} · ${b.why === "unknown" ? `라이다에 ${HELD_SIDE[b.side] ?? "가는 길이"} 안 보여` : `${HELD_SIDE[b.side] ?? "가는 길이"} 막혀`} 기다리는 중 ${Math.round(Number(b.since_s))} s${b.limit_s == null ? "" : ` / ${Math.round(Number(b.limit_s))} s`} · ${b.why === "unknown" ? "보이면" : "치우면"} 이어서 갑니다` });
  const cv = status.covered_wait;  // no beam from a direction the map has a wall in: it waits, and goes on (lead 2026-12-24)
  if (cv) rows.push({ key: "covered_wait", cls: "warn",
    text: `라이다 앞이 가려졌는지 봐 주세요 · 지도에는 벽이 있는데 돌아오는 빛이 없습니다 · ${Math.round(Number(cv.since_s))} s 째 서 있고, 치우면 스스로 이어서 갑니다` });
  const c = status.cap_zero;
  if (c) rows.push({ key: "cap_zero", cls: "note", text: `장애물 층이 멈춤 유지 중 · ${c.check} · ${c.reason}` });
  const pending = Array.isArray(status.record_close_pending) ? status.record_close_pending : [];
  if (pending.length) rows.push({ key: "record_close", cls: "note", text: `작업 기록 닫는 중 · #${pending.join(", #")}` });
  return rows;
}

// Refusal bundle 2 (plan 4): the adopted case-A path to draw -- only while its mission is the active one (not gated on a
// confirmation: it shows what the mission drives, whatever the console is doing).
export function caseAViewFor(status, activeMissionId) {
  const v = status && status.case_a_view;
  if (!v || activeMissionId == null || v.mission_id !== activeMissionId) return null;
  return v;
}

// PR-c2 (Ay-1, Cx-P2-5): on the full transport, what the operating preconditions covered.
const SCOPE_TEXT = { C5: "C5 출발–삽입 통로", C11: "C11 시험 팔레트·질량·승강", C13: "C13 빈 차 제동" };
export function scopeText(status) {
  const s = status && status.precondition_scope;
  if (!s) return "";
  return `사전 점검 범위: ${Object.keys(s).map((k) => SCOPE_TEXT[k] ?? k).join(" · ")}`;
}

// PR-c2 "two results, in order": the session's final verdict (the CLI's exit too), after the run record closed.
const VERDICT_TEXT = { done: "완료", not_done: "미완료", record_incomplete: "실행 기록 불완전",
  release_timeout: "보드 해제 실패", camera_close_failed: "카메라 닫기 실패" };
export function finalText(final) {
  if (!final || final.t !== "real_final") return "";
  const v = VERDICT_TEXT[final.verdict] ?? final.verdict;
  const parts = [`세션 종료 · ${v} · 종료 코드 ${final.exit} · ${final.reason ?? "—"}`];
  // what a teleop finish after a blocked return checks first (Codex PR-c2 impl round 3 P1-3)
  if (final.claim_released != null) parts.push(final.claim_released ? "장치 해제됨" : "장치 해제 안 됨");
  const ir = final.insert_record;
  if (ir) parts.push(ir.state === "closed" ? "삽입 기록 닫힘" : `삽입 기록 열림 (${ir.state})`);
  // refusal bundle 1 (plan 2.6): a run that ended on SLAM -- its class's reason and the one line the runner chose;
  // that end's own line replaces an earlier mission's return handoff (Codex impl round 1 P1-2)
  const se = final.slam_end;
  if (se && se.line) parts.push(`${se.reason} · ${se.line}`);
  const handoff = se && se.line ? "" : returnHandoffText(final);
  if (handoff) parts.push(handoff);
  return parts.join(" · ");
}

// plan row 4b (lead 2026-12-07, Codex PR-c2 impl round 5-6 P2): the teleop-assisted finish is the return's only, on
// a day no cargo state was usable at the start (row 4b), when it ended on the obstacle handling, the run record is
// complete and the run's end shows the device released and this insert record closed; a Tracking timeout in the
// return only when its last ticks were obstacle holds (the run record shows them); otherwise the field recovery. Any
// other end offers nothing here.
function returnHandoffText(final) {
  const deadline = deadlineHandoffText(final);
  if (deadline !== null) return deadline;
  const why = String(final.last_result?.outcome === "cancelled" ? final.last_result.reason ?? "" : "");
  const obstacle = why.endsWith("obstacle_no_progress in return_home");
  const timeout = why.endsWith("Tracking timeout in return_home");
  if (!obstacle && !timeout) return "";
  if (final.record_complete === false) return "실행 기록이 불완전해 원격조종 인계 판단을 보류합니다 · 현장 복구 절차로 마칩니다";
  const unapproved = Array.isArray(final.inside_free_unapproved) ? final.inside_free_unapproved : [];
  if (!(unapproved.includes("loaded") && unapproved.includes("unloaded"))) {
    return "차체 안 비우기 승인이 있는 운행의 귀환 정지 · 원격조종 보조 대상이 아니므로 현장 복구 절차로 마칩니다";
  }
  const ready = final.claim_released === true && final.insert_record?.state === "closed";
  if (!ready) return "귀환이 섰지만 장치 해제·삽입 기록 닫힘이 확인되지 않아 현장 복구 절차로 마칩니다";
  if (obstacle) return "귀환이 장애물 처리로 섰습니다 · 원격조종으로 귀환을 마치고 원격조종 보조 완주로 기록합니다";
  return "귀환 추종 시간 초과 · 실행 기록에서 귀환 마지막 틱이 장애물 hold 였을 때만 원격조종으로 마치고, 아니면 현장 복구 절차로 마칩니다";
}

// #23 C3 (lead 2026-12-07, docs/plans/2026-12-07-real-return-progress.md): on the real core a stalled return goes on
// to the run's deadline instead of ending on a progress judgement. That deadline is the teleop finish's only when it
// was found clean at a tick start (no latch in this mission), the return running after its withdrawn answer, no STOP or
// DISARM waiting, the closing DISARM confirmed, the record complete, the device released, this mission's insert record
// closed, and on a row 4b day with no cargo state usable. null: not this end (the older rules read it).
function deadlineHandoffText(final) {
  const s = final.end_snapshot;
  if (final.reason !== "deadline" || !s || s.cause !== "deadline" || s.phase !== "return_home") return null;
  const field = "현장 복구 절차로 마칩니다";
  if (final.record_complete !== true) return `실행 기록이 불완전해 원격조종 인계 판단을 보류합니다 · ${field}`;
  // every piece of evidence explicit (Codex #23 impl round 1 P2-1): a missing field is not a pass
  if (s.status !== "running" || s.withdrawn !== true) return `귀환이 진행 중인 상태로 끝나지 않았습니다 · ${field}`;
  if (s.latched_in_mission !== false) return `임무 중 비상 정지(래치)가 있었거나 확인되지 않습니다 · ${field}`;
  if (s.emergency_queued !== false) return `운행 끝에 처리되지 않은 STOP/DISARM 이 있거나 확인되지 않습니다 · ${field}`;
  const unapproved = Array.isArray(final.inside_free_unapproved) ? final.inside_free_unapproved : [];
  if (!(unapproved.includes("loaded") && unapproved.includes("unloaded"))) {
    return `차체 안 비우기 승인이 있는 운행의 귀환 기한 종료 · 원격조종 보조 대상이 아니므로 ${field}`;
  }
  const ir = final.insert_record;
  const ready = final.closing === "confirmed" && final.claim_released === true && ir?.state === "closed"
    && s.mission_id != null && ir?.mission_id != null && ir.mission_id === s.mission_id;
  if (!ready) return `귀환이 기한에 섰지만 종료 DISARM 확인·장치 해제·이 임무의 삽입 기록 닫힘이 확인되지 않아 ${field}`;
  const n = Number(final.stall_warnings ?? 0);
  return `귀환이 운행 기한까지 끝나지 않았습니다 (진척 경고 ${n}회) · 원격조종으로 귀환을 마치고 원격조종 보조 완주로 기록합니다`;
}
