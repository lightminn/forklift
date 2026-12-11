// The console hub's mode bar (plan docs/plans/2026-12-10-console-hub.md, PR-2): what the page draws from the hub's
// status (GET /hub/status, pushed on /hub/api) and the requests it sends. One press switches (no dialog, bench rule);
// a failed switch and an unconfirmed stop go to the top row, with "이전 모드로 되돌리기" (lead 2026-12-10). Pure: the
// DOM side is hub_dom.js.

export const MODE_KO = { teleop: "원격조종", bench: "벤치", operating: "운용", off: "끔" };
const STEP_KO = { lock: "보드 해제 대기", port: "백엔드 포트", start: "새 모드 시작", restart_limit: "재시작 한도" };
const SWITCH_HINT = "바꾸면 지금 모드는 차를 세우고(DISARM) 닫힌 뒤 새 모드가 켜집니다";

const ko = (mode) => MODE_KO[mode] ?? String(mode ?? "—");

function clock(unix) {
  if (!Number.isFinite(unix)) return "";
  const d = new Date(unix * 1000);
  return `${String(d.getHours()).padStart(2, "0")}:${String(d.getMinutes()).padStart(2, "0")}`;
}

function lastLine(tail) {
  return Array.isArray(tail) && tail.length ? String(tail[tail.length - 1]) : "";
}

// the same run's closing verdict when it was not a confirmed stop (Codex PR-3 r1 P2-6): beside whatever ended it
function unconfirmed(x) {
  const v = x?.verdict;
  if (v && v.stop && v.stop !== "confirmed") return `정지 확인 없음${v.reason ? `: ${v.reason}` : ""}`;
  // an operating run that left no closing verdict (killed, or its fd lost) is not a confirmed stop (r2 new P2)
  if (!v && x?.mode === "operating" && x?.code !== 2) return "종료 판정 없음";
  return "";
}

// why a console ended in its own words (the operating run's refusal list or end reason, PR-3), else its last line
function said(x) {
  return Array.isArray(x?.why) && x.why.length ? x.why.join(" · ") : lastLine(x?.tail);
}

// The bar, the top row and the one action from a hub_status; null when it is not the hub's status.
// ``live`` false: the /hub/api socket closed and the new one has not sent its first status yet -- every control is
// held, since a request now would carry the old screen's epoch (a restarted hub counts from 0 again; Codex PR-2 r1 P2-3).
export function hubView(st, { clientId = null, live = true } = {}) {
  if (!st || st.t !== "hub_status") return null;
  const modes = [...(Array.isArray(st.modes) ? st.modes : []), "off"];
  const switching = st.switching ?? null;
  const other = st.lease_holder != null && st.lease_holder !== clientId;
  const blocked = !live ? "허브에 다시 연결하는 중" : switching ? "모드 바꾸는 중"
    : other ? "다른 화면이 조종 권한을 가짐" : null;
  // the mode already running is not pressed again: the hub would restart its console (Codex PR-2 r1 P2-1); after an
  // exit or a failure the top row's own button restarts it
  const running = (mode) => mode === st.mode && (mode === "off" || Boolean(st.child?.listening && !st.failed));
  const buttons = modes.map((mode) => ({ mode, label: ko(mode), pressed: mode === st.mode,
                                          disabled: blocked !== null || running(mode),
                                          title: blocked ?? (running(mode) ? "실행 중" : "") }));
  let line;
  if (switching && switching.step === "reaping") {
    line = `${ko(switching.from)} 콘솔이 종료됨 · 남은 프로세스 정리 중`;
  } else if (switching) {
    line = `모드 바꾸는 중 · ${switching.from && switching.from !== "off" ? `${ko(switching.from)} 닫는 중(정지 확인) → ` : ""}`
      + (switching.to === "off" ? "콘솔 끄는 중" : `${ko(switching.to)} 켜는 중`);
  } else if (st.mode === "off") {
    line = "콘솔 꺼짐";
  } else if (st.child && st.child.listening) {
    line = `${ko(st.mode)} 실행 중${st.child.since ? ` · ${clock(st.child.since)} 부터` : ""}`;
  } else if (st.child) {
    line = `${ko(st.mode)} 켜는 중`;
  } else {
    line = `${ko(st.mode)} 꺼져 있음`;
  }
  let why = null;
  let action = null;
  const f = st.failed ?? null;
  const ex = st.last_exit ?? null;
  if (f) {
    const parts = [`모드 전환 실패 (${STEP_KO[f.step] ?? f.step}): ${f.reason ?? ko(f.mode)}`];
    if (Number.isInteger(f.code) && !f.why && !String(f.reason ?? "").includes("exit")) parts.push(`exit ${f.code}`);
    if (f.holder) parts.push(`보드 보유: pid ${f.holder.pid} (${f.holder.tool ?? "?"})`);
    const tail = f.why ? "" : lastLine(f.tail); // a refusal list is in the reason already
    if (tail && !String(f.reason ?? "").includes(tail)) parts.push(tail);
    // a console reported late that has since ended by itself: its exit too (Codex PR-2 r1 P2-2)
    // the same run only: the failure's pid and the exit's (Codex PR-2 r2 P2-4)
    const endedLate = f.step === "start" && Number.isInteger(f.pid) && !st.child && ex && ex.pid === f.pid;
    if (endedLate) parts.push(`이후 종료 (exit ${ex.code})${said(ex) ? `: ${said(ex)}` : ""}`);
    if (endedLate && unconfirmed(ex)) parts.push(unconfirmed(ex));
    // the stop this switch could not confirm stays beside its failure (Codex PR-2 r1 P2-2)
    if (st.last_stop?.warning) parts.push(st.last_stop.warning);
    why = { tone: "bad", text: parts.join(" · ") };
    if (f.step === "restart_limit" || (endedLate && !st.previous_mode)) {
      action = { kind: "mode", to: f.mode, label: `다시 켜기 (${ko(f.mode)})` };
    } else if (st.previous_mode) action = { kind: "revert", label: `이전 모드로 되돌리기 (${ko(st.previous_mode)})` };
  } else if (!switching && !st.child && st.mode !== "off" && ex && ex.mode === st.mode) {
    const text = said(ex);
    const stop = unconfirmed(ex);
    // an operating run that ended with exit 0 and a confirmed stop finished: its end is a result, not a fault
    const done = ex.mode === "operating" && ex.code === 0 && !stop;
    why = { tone: done ? "wait" : "bad",
            text: `${ko(ex.mode)} 콘솔이 ${done ? "끝남" : "종료됨"} (exit ${ex.code})${text ? `: ${text}` : ""}`
                  + (stop ? ` · ${stop}` : "") };
    action = { kind: "mode", to: st.mode, label: "다시 켜기" };
  } else if (!switching && st.last_stop && st.last_stop.warning) {
    why = { tone: "wait", text: `${st.last_stop.warning} · 새 모드는 정지 확인 뒤에 움직입니다` };
  }
  if (action) action.disabled = blocked !== null;
  return { buttons, line, hint: switching ? "" : SWITCH_HINT, why, action };
}

const GATE_KO = {
  "handover:no_state": "보드 상태가 오지 않음",
  "handover:waiting_disarmed": "보드가 DISARMED 가 되기를 기다림",
  "handover:standing": "바퀴 정지 확인 중",
  "handover:no_wheel_measurement": "바퀴 측정 없음 — DISARMED 유지로 대신함",
};
const EVIDENCE_KO = {
  wheels_still: "두 바퀴 정지",
  one_wheel_still: "한쪽 바퀴만 읽고 정지",
  outputs_off_only: "바퀴 측정 없음 · 출력 꺼짐만 확인(차 정지는 재지 않음)",
};

// The new console's hand-over gate (bench_state.handover, plan 3): what it waits for, or what it opened on -- the
// operator can tell a measured stand from outputs merely off (Codex PR-2 r1 P2-6). null: no gate.
export function handoverText(h) {
  if (!h) return null;
  if (!h.opened) {
    const need = Number.isFinite(h.need_s) ? ` · ${(h.stand_s ?? 0).toFixed(1)}/${h.need_s} s` : "";
    return { tone: "wait", text: `이전 모드 정지 확인 대기 — ${GATE_KO[h.reason] ?? h.reason ?? "?"}${need}` };
  }
  const e = h.evidence;
  if (!e) return null;
  return { tone: e.kind === "outputs_off_only" ? "wait" : "ok",
           text: `정지 확인 근거: ${EVIDENCE_KO[e.kind] ?? e.kind} ${Number(e.stand_s ?? 0).toFixed(1)} s` };
}

// The request a press sends on /hub/api: the hub's own epoch, this page's client id and, while this page holds the
// lease, the lease id its backend gave it (the hub never shows it; Codex PR-1b r1 P2-6).
export function hubRequest(kind, st, { to = null, clientId = null, leaseId = null, requestId = null } = {}) {
  const msg = { t: kind, epoch: st?.epoch ?? null, client_id: clientId, request_id: requestId };
  if (kind === "mode") msg.to = to;
  if (leaseId) msg.lease_id = leaseId;
  return msg;
}

const REPLY_KO = {
  switching: "모드 바꾸는 중 · 끝난 뒤 다시 누르세요",
  stale_epoch: "허브 상태가 바뀜 · 다시 누르세요",
  lease_held_by_another: "다른 화면이 조종 권한을 가짐",
  no_previous_mode: "되돌릴 이전 모드 없음",
  closing: "허브가 종료 중",
};

// A refused request in words (null when it went through, or when it failed at a step the top row shows).
export function hubReplyText(reply) {
  if (!reply || reply.ok) return null;
  const why = String(reply.why ?? "");
  if (REPLY_KO[why]) return REPLY_KO[why];
  if (why.startsWith("mode_not_configured:")) return `${ko(why.split(":")[1])} 모드는 아직 설정되지 않음`;
  if (why.startsWith("unknown_mode:")) return `모르는 모드: ${why.split(":")[1]}`;
  if (STEP_KO[why]) return null; // a failed step: the top row already says it, with its reason
  return why || "모드 요청 실패";
}
