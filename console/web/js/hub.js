// The console hub's mode bar (plan docs/plans/2026-12-10-console-hub.md, PR-2): what the page draws from the hub's
// status (GET /hub/status, pushed on /hub/api) and the requests it sends. One press switches (no dialog, bench rule);
// a failed switch and an unconfirmed stop go to the top row, with "이전 모드로 되돌리기" (lead 2026-12-10). Pure: the
// DOM side is hub_dom.js.

export const MODE_KO = { teleop: "원격조종", bench: "벤치", operating: "운용", off: "끔" };
const STEP_KO = { lock: "보드 해제 대기", port: "백엔드 포트", start: "새 모드 시작", restart_limit: "재시작 한도" };
const SWITCH_HINT = "바꾸면 지금 모드는 차를 세우고(DISARM) 닫힌 뒤 새 모드가 켜집니다";
// the hub's flash job (plan 7.4, 7.9; ③a-2): no console runs while it is active; done / ended wait for a mode press
const FLASH_ACTIVE = ["waiting_dfu", "writing", "verified", "failed"];
const FLASH_STAGE_KO = { waiting_dfu: "BOOT0 대기", writing: "쓰는 중", verified: "검증됨 · 앱 복귀 대기", failed: "실패",
                         done: "끝", ended: "정비 종료됨" };
export const BOOT0_PROMPT = "BOOT0 를 누른 채 전원을 껐다 켜세요 (Jetson 도 다시 켜집니다). 켜진 뒤 BOOT0 를 떼세요";

// The top row and its actions for an open flash job; null without one.
export function flashView(st) {
  const job = st?.flash?.job ?? null;
  if (!job) return null;
  const cancel = job.write_started ? null : { kind: "flash_cancel", label: "취소" };
  const seen = st.flash.dfu_seen;
  let text;
  let tone = "wait";
  let action = null;
  let action2 = null;
  if (job.stage === "waiting_dfu") {
    text = job.prompt ? BOOT0_PROMPT : "콘솔 닫는 중 · 보드 해제 대기";
    if (job.reason) text += ` · ${job.reason}`;
    if (seen && seen.count > 1) text += ` · ROM DFU 장치 ${seen.count} 개: 보드 하나만 꽂으세요`;
    else if (seen && !seen.at_board) text += " · ROM DFU 장치가 등록된 보드 자리에 있지 않음";
    // the console this flash closed did not confirm its stop: said beside the prompt (plan 7.4; Codex 3a-2 r1 P2)
    if (st.last_stop?.warning) text += ` · ${st.last_stop.warning}`;
    action = cancel;
  } else if (job.stage === "writing") {
    text = `펌웨어 쓰는 중 (${job.attempts}회째, ${job.label}) · 전원을 끄지 마세요`;
  } else if (job.stage === "verified") {
    text = `펌웨어 검증 완료 · 앱 복귀 기다리는 중${job.reason ? ` · ${job.reason}` : ""}`;
    // an app that does not come back after a plain power cycle: write again from the page (r1 P2)
    if (job.reason) action = { kind: "flash_retry", label: `다시 굽기 (${job.label})` };
  } else if (job.stage === "failed") {
    tone = "bad";
    text = `펌웨어 굽기 실패 (${job.step ?? "?"}): ${job.reason ?? ""}`
      + (job.write_started ? " · 보드가 일부만 쓰였을 수 있음: 다시 시도하세요" : "");
    action = { kind: "flash_retry", label: `다시 시도 (${job.label || "이미지 고르기"})` };
    action2 = cancel;
  } else if (job.stage === "done") {
    tone = "ok";
    text = `펌웨어 굽기 끝: ${job.identity} · 모드를 고르세요`;
  } else {
    text = `펌웨어 정비 종료됨${job.why ? `: ${job.why}` : ""} · 모드를 고르세요`;
  }
  return { active: FLASH_ACTIVE.includes(job.stage), job, why: { tone, text }, action, action2,
           line: `펌웨어 굽기 · ${FLASH_STAGE_KO[job.stage] ?? job.stage}` };
}

// The 펌웨어 control from GET /hub/firmware: the images (a refused one disabled with its reason) and why 굽기 is off.
// A failed job's retry needs no running app (the board may be half written): only the udev reason holds it.
export function firmwareChoices(fw, st) {
  if (!fw || fw.t !== "hub_firmware" || !fw.configured) return null;
  const job = st?.flash?.job ?? null;
  const retry = job?.stage === "failed" || (job?.stage === "verified" && Boolean(job.reason));
  const why = job && FLASH_ACTIVE.includes(job.stage) && !retry ? "펌웨어 정비 중"
    : (retry ? fw.ready : fw.entry) ?? null;
  const images = (Array.isArray(fw.images) ? fw.images : []).map((i) => ({
    label: i.label, sha256: i.sha256, disabled: Boolean(i.problem),
    text: i.problem ? `${i.label} — ${i.problem}` : `${i.label} — ${i.identity}`,
  }));
  const none = images.every((i) => i.disabled) ? "구울 수 있는 이미지 없음 (tools/hwday/firmware_push.sh)" : null;
  return { images, why: why ?? none, kind: retry ? "flash_retry" : "flash", jobId: retry ? job.job_id : null,
           preferred: retry ? job.label : null };
}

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
  const fl = flashView(st);
  const blocked = !live ? "허브에 다시 연결하는 중" : fl?.active ? "펌웨어 굽는 중" : switching ? "모드 바꾸는 중"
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
  } else if (fl) {
    line = fl.line;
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
  let action2 = null;
  const f = st.failed ?? null;
  const ex = st.last_exit ?? null;
  if (fl) {
    ({ why, action, action2 } = fl);
  } else if (f) {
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
  // a flash job's own actions are held only by what holds every request (no live socket, another page's lease)
  const held = !live ? "허브에 다시 연결하는 중" : other ? "다른 화면이 조종 권한을 가짐" : null;
  if (action) action.disabled = (fl ? held : blocked) !== null;
  if (action2) action2.disabled = held !== null;
  const firmware = { disabled: (fl?.active ? null : blocked) !== null || held !== null,
                     title: held ?? (fl?.active ? "" : blocked) ?? "" };
  return { buttons, line, hint: switching || fl?.active ? "" : SWITCH_HINT, why, action, action2, firmware };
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
export function hubRequest(kind, st, { to = null, clientId = null, leaseId = null, requestId = null, label = null,
                                      sha256 = null, jobId = null } = {}) {
  const msg = { t: kind, epoch: st?.epoch ?? null, client_id: clientId, request_id: requestId };
  if (kind === "mode") msg.to = to;
  if (kind === "flash" || kind === "flash_retry") Object.assign(msg, { label, sha256 });
  if (kind === "flash_retry" || kind === "flash_cancel") msg.job_id = jobId;
  if (leaseId) msg.lease_id = leaseId;
  return msg;
}

const REPLY_KO = {
  switching: "모드 바꾸는 중 · 끝난 뒤 다시 누르세요",
  stale_epoch: "허브 상태가 바뀜 · 다시 누르세요",
  lease_held_by_another: "다른 화면이 조종 권한을 가짐",
  no_previous_mode: "되돌릴 이전 모드 없음",
  closing: "허브가 종료 중",
  maintenance: "펌웨어 정비 중 · 굽기를 끝내거나 취소한 뒤 모드를 고르세요",
  flash_not_configured: "이 허브는 펌웨어 굽기가 켜져 있지 않음",
  stale_job: "굽기 작업이 바뀜 · 다시 누르세요",
  write_started: "이미 쓰기 시작함 · 취소할 수 없음",
  image_changed: "이미지가 목록을 연 뒤 바뀜 · 펌웨어 목록을 다시 여세요",
  image_missing: "그 이미지가 없음 · 펌웨어 목록을 다시 여세요",
};

// A refused request in words (null when it went through, or when it failed at a step the top row shows).
export function hubReplyText(reply) {
  if (!reply || reply.ok) return null;
  const why = String(reply.why ?? "");
  if (REPLY_KO[why]) return REPLY_KO[why];
  if (why.startsWith("mode_not_configured:")) return `${ko(why.split(":")[1])} 모드는 아직 설정되지 않음`;
  if (why.startsWith("unknown_mode:")) return `모르는 모드: ${why.split(":")[1]}`;
  if (why.startsWith("flash_refused:")) return `굽기 거부: ${why.slice("flash_refused:".length)}`;
  if (STEP_KO[why]) return null; // a failed step: the top row already says it, with its reason
  return why || "모드 요청 실패";
}
