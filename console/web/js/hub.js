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

// The bar, the top row and the one action from a hub_status; null when it is not the hub's status.
export function hubView(st, { clientId = null } = {}) {
  if (!st || st.t !== "hub_status") return null;
  const modes = [...(Array.isArray(st.modes) ? st.modes : []), "off"];
  const switching = st.switching ?? null;
  const other = st.lease_holder != null && st.lease_holder !== clientId;
  const blocked = switching ? "모드 바꾸는 중" : other ? "다른 화면이 조종 권한을 가짐" : null;
  const buttons = modes.map((mode) => ({ mode, label: ko(mode), pressed: mode === st.mode, disabled: blocked !== null,
                                          title: blocked ?? "" }));
  let line;
  if (switching && switching.step === "reaping") {
    line = `${ko(switching.from)} 콘솔이 종료됨 · 남은 프로세스 정리 중`;
  } else if (switching) {
    line = `모드 바꾸는 중 · ${switching.from && switching.from !== "off" ? `${ko(switching.from)} 닫는 중(정지 확인) → ` : ""}`
      + `${ko(switching.to)} 켜는 중`;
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
    if (Number.isInteger(f.code) && !String(f.reason ?? "").includes("exit")) parts.push(`exit ${f.code}`);
    if (f.holder) parts.push(`보드 보유: pid ${f.holder.pid} (${f.holder.tool ?? "?"})`);
    const tail = lastLine(f.tail);
    if (tail && !String(f.reason ?? "").includes(tail)) parts.push(tail);
    why = { tone: "bad", text: parts.join(" · ") };
    if (f.step === "restart_limit") action = { kind: "mode", to: f.mode, label: `다시 켜기 (${ko(f.mode)})` };
    else if (st.previous_mode) action = { kind: "revert", label: `이전 모드로 되돌리기 (${ko(st.previous_mode)})` };
  } else if (!switching && !st.child && st.mode !== "off" && ex && ex.mode === st.mode) {
    const tail = lastLine(ex.tail);
    why = { tone: "bad", text: `${ko(ex.mode)} 콘솔이 종료됨 (exit ${ex.code})${tail ? `: ${tail}` : ""}` };
    action = { kind: "mode", to: st.mode, label: "다시 켜기" };
  } else if (!switching && st.last_stop && st.last_stop.warning) {
    why = { tone: "wait", text: `${st.last_stop.warning} · 새 모드는 정지 확인 뒤에 움직입니다` };
  }
  if (action) action.disabled = blocked !== null;
  return { buttons, line, hint: switching ? "" : SWITCH_HINT, why, action };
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
