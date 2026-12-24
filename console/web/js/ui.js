// Panel rendering from the latest vehicle state. Buttons are only enabled when the
// request could be accepted; the vehicle still decides and may reject.

import { controlProfile, escapeState, forbidText, liftControls, recoveryNote, videoStaleAfterS, palletKindLabel, permitText, rearmState, resumeState, resumeSteps, standWhy, stopInstruction, stopKind } from "./profile.js";
import { blockReason, carriedLabel, currentDestination, missionProgress, PHASES, selectable, subtaskOf } from "./wizard.js";
import { badge as alarmBadge, blockedText, queueStopText } from "./health.js";
import { shownMode } from "./placement.js";
import { summarize } from "./summary.js";
import { bypassBanner } from "./realstatus.js";
import { poseSourceChip } from "./sitemap.js";
import { batteryChip } from "./battery.js";
import { capView, partsRows, sessionLines } from "./parts.js";
import { surveyCard } from "./survey.js";
import { linkChip } from "./goto.js";
import { STUCK_KO } from "./hub.js";
import { bayCheckKey, candidateButtons, placeActions, relocActions, relocOf, relocSummary } from "./reloc.js";
import { poseBand, poseCheckOf, startBand } from "./posecheck.js";
import { ACTIVE as MISSION_ACTIVE, adviceText, destinationLabel, reasonText, noteText, recoveryGuide, sessionButtons, slamLabel } from "./results.js";

const MODE_KO = { AUTO: "자동 주행", TELEOP: "수동 조종", PAUSED: "대기", STOPPED: "정지됨" };
const MODE_CLS = { AUTO: "acc", TELEOP: "tel", PAUSED: "ok", STOPPED: "crit" };
const STATUS = {
  accepted: ["acc", "수락"],
  preparing: ["acc", "준비 중"],
  running: ["acc", "실행 중"],
  paused: ["warn", "일시정지"],
  held: ["warn", "보류"],
  resuming: ["acc", "재개 중"],
  done: ["ok", "완료"],
  failed: ["crit", "실패"],
  cancelled: ["", "취소됨"],
  recovering: ["acc", "복구하며 물러나는 중"],
  recovery_required: ["crit", "복구 필요"],
};
const STEP_KO = {
  stop_confirmed: "정지 확인",
  state_verified: "실제 상태 확인",
  frame_reexpressed: "보정 반영",
  path_rechecked: "경로 재검사",
};
const PALLET_STATE = { available: "대기", carried: "적재 중", delivered: "하역 완료" };

const $ = (id) => document.getElementById(id);
const deg = (rad) => {
  const d = (rad * 180) / Math.PI;
  return (Math.abs(d) < 0.05 ? 0 : d).toFixed(1); // no "-0.0"
};
const esc = (s) => String(s).replace(/[&<>"']/g, (ch) => `&#${ch.charCodeAt(0)};`);

function chip(el, cls, text) {
  el.className = `chip ${cls}`.trim();
  el.innerHTML = cls ? `<i></i>${esc(text)}` : esc(text);
}

function badge(el, cls, text) {
  el.className = `badge ${cls}`.trim();
  el.textContent = text;
}

// "P-1 → D-1 · " when the vehicle names the mission's targets, else nothing
const route = (mi) => (mi.pallet_id ? `${mi.pallet_id} → ${mi.destination_id ?? "?"} · ` : "");

export function renderPallets(targets, onPick, load = null) {
  const box = $("pallet-list");
  const checked = document.querySelector('input[name="pal"]:checked')?.value;
  const firstList = box.children.length === 0;
  box.innerHTML = "";
  for (const p of targets.pallets) {
    const lab = document.createElement("label");
    lab.className = "pal";
    const avail = selectable(p, load);
    const carried = carriedLabel(p, load); // plan D5 6c: the pallet on the forks, delivered as it is carried
    lab.innerHTML = `<input type="radio" name="pal" value="${esc(p.pallet_id)}"><span><b>${esc(p.pallet_id)} · ${esc(palletKindLabel(p.kind))}</b><small>${Number.isFinite(p.depth_m) && Number.isFinite(p.width_m) ? `${Math.round(p.depth_m * 1000)} × ${Math.round(p.width_m * 1000)} mm` : "크기 모름"} · ${p.pose ? `(${p.pose.x_m.toFixed(1)}, ${p.pose.y_m.toFixed(1)}) m` : "포크 위"}</small></span><span class="chip ${avail ? "" : "ok"}">${esc(carried ?? PALLET_STATE[p.state] ?? p.state)}</span>`;
    const input = lab.querySelector("input");
    input.disabled = !avail;
    input.checked = avail && p.pallet_id === checked;
    input.addEventListener("change", onPick);
    box.appendChild(lab);
  }
  // a first list picks the first available pallet; later lists never swap in another one
  if (firstList && !document.querySelector('input[name="pal"]:checked')) {
    const first = box.querySelector("input:not(:disabled)");
    if (first) first.checked = true;
  }
  const dest = $("dest");
  const firstDest = dest.options.length === 0;
  const keep = dest.value;
  dest.innerHTML =
    '<option value="">하역 위치를 고르세요</option>' +
    targets.destinations
      .map((d) => `<option value="${esc(d.destination_id)}">${esc(destinationLabel(d.destination_id))} · (${d.pose.x_m.toFixed(1)}, ${d.pose.y_m.toFixed(1)}) m</option>`)
      .join("");
  if (keep && targets.destinations.some((d) => d.destination_id === keep)) dest.value = keep;
  else if (firstDest && targets.destinations.length) dest.value = targets.destinations[0].destination_id;
  else dest.value = "";
  $("targets-rev").textContent = `rev ${targets.targets_revision}`;
}

const PLAY = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M8 5v14l11-7z"/></svg>';

function subtaskList(t) {
  return t.subtasks.map((s, i) => `<li class="${s.kind}"><b>${String(i + 1).padStart(2, "0")}</b><span>${esc(s.name)}</span></li>`).join("");
}

export function renderTemplates(list, selected, onPick) {
  const box = $("wz-templates");
  if (!list.length) {
    box.innerHTML = '<div class="notice">이 차량이 지원하는 작업 종류가 없거나 검색과 맞는 것이 없습니다.</div>';
    return;
  }
  box.innerHTML = list
    .map(
      (t) => `<button type="button" class="tpl" data-code="${esc(t.code)}" aria-pressed="${t.code === selected}">
        <span class="tpl-ico">${PLAY}</span>
        <span class="tpl-name">${esc(t.name)}<span class="tpl-tag">console/1</span></span>
        <span class="chev" aria-hidden="true">›</span>
        <span class="tpl-code">${esc(t.code)} · ${t.subtasks.length}단계</span>
        <span class="tpl-sub">${esc(t.summary)}</span>
        <ol class="subtasks">${subtaskList(t)}</ol>
      </button>`,
    )
    .join("");
  for (const el of box.querySelectorAll(".tpl")) el.addEventListener("click", () => onPick(el.dataset.code));
}

export function renderWizard(wz, ctx) {
  for (const li of document.querySelectorAll(".wz-steps li")) {
    const s = Number(li.dataset.step);
    if (s === wz.step) li.setAttribute("aria-current", "step");
    else li.removeAttribute("aria-current");
    li.classList.toggle("done", s < wz.step);
  }
  for (const p of document.querySelectorAll("[data-step-panel]")) p.hidden = Number(p.dataset.stepPanel) !== wz.step;
  $("wz-back").hidden = wz.step === 1;
  $("wz-next").hidden = wz.step === 3;
  $("m-start").hidden = wz.step !== 3;
  $("q-add").hidden = $("q-save-preset").hidden = wz.step !== 3; // mission queue plan D9
  const picked = Boolean(ctx.selection.pallet && ctx.selection.destination);
  $("q-add").disabled = !picked;
  $("q-save-preset").disabled = !picked || !ctx.hasLease;
  $("q-save-preset").title = ctx.hasLease ? "" : "조종 권한이 있는 탭에서만 저장할 수 있습니다";
  $("wz-next").disabled = !ctx.nextOk;
  const why = blockReason(ctx.block);
  $("m-start").disabled = Boolean(why) || !ctx.selection.pallet || !ctx.selection.destination;
  const queued = wz.step === 3 && ctx.queueRunning ? "대기열이 실행 중입니다 · 작업 시작을 누르면 대기열을 먼저 멈춥니다" : "";
  $("wz-why").textContent = ctx.note || (wz.step === 3 ? why ?? queued : "");
  if (wz.step === 3 && ctx.template) {
    const sel = ctx.selection;
    $("wz-review").innerHTML = `<dt>작업 종류</dt><dd>${esc(ctx.template.name)} <span class="mono hint">${esc(ctx.template.code)}</span></dd>
      <dt>팔레트</dt><dd class="mono">${esc(sel.pallet ?? "—")}</dd>
      <dt>하역 위치</dt><dd class="mono">${esc(sel.destination ?? "—")}</dd>
      <dt>대상 목록</dt><dd class="mono">rev ${esc(sel.revision ?? "—")}</dd>`;
    $("wz-review-steps").innerHTML = subtaskList(ctx.template);
  }
}

export function log(text, level = "") {
  const li = document.createElement("li");
  if (level) li.className = level;
  li.innerHTML = `<time>${new Date().toTimeString().slice(0, 8)}</time><span></span>`;
  li.querySelector("span").textContent = text;
  const ol = $("log");
  ol.prepend(li);
  while (ol.children.length > 200) ol.lastChild.remove();
}

export function render(m) {
  if (m.alarms) renderHealth(m); // status panel plan D4: drawn whatever the connection
  const st = m.session.state;
  renderParts(m, st);
  renderSurvey(m, st);
  const gens = m.session.generations;
  // the real truck's bypassed checks (5c-1): shown as long as they are bypassed
  const bypass = bypassBanner(m.session.realStatus);
  const bypassEl = document.getElementById("real-bypass");
  if (bypassEl) {
    bypassEl.hidden = bypass === "";
    bypassEl.textContent = bypass;
  }
  const lease = m.session.hasLease;
  $("gens").textContent = `epoch ${gens.session_epoch ?? "—"} · control ${gens.control_gen ?? "—"} · arm ${gens.arm_gen ?? "—"}`;
  const w = m.session.welcome;
  const backend = w ? { mock: "가짜 차량", isaac: "Isaac Sim", real: "실차" }[w.backend] ?? w.backend : "연결 중";
  $("vehicle-id").textContent = w?.vehicle_id ?? "—";
  $("backend-label").textContent = backend;
  $("d-id").textContent = w?.vehicle_id ?? "—";
  $("d-sub").textContent = w ? `${backend} · session ${w.session_epoch}${w.capabilities?.provisional_limits && w.capabilities?.control !== false ? " · 잠정 상한" : ""}` : "연결 중";
  $("l-ep").textContent = `ws://${location.host}/api/v1/control`;
  // plan 2026-12-22 D9: up or not, and how old the newest state is (a link up with no state is not a live truck)
  chip($("link-chip"), ...linkChip({ up: m.link.up, lastStateAtMs: m.link.lastStateAt ?? null, nowMs: performance.now() }));
  $("l-rtt").textContent = m.link.up && m.link.tickGapMs !== null ? `${Math.round(m.link.tickGapMs)} ms` : "—";
  $("lease").textContent = lease ? "조종 권한: 이 기기" : "조종 권한 받기";
  $("lease").setAttribute("aria-pressed", String(lease));
  const prof = controlProfile(w?.capabilities);
  const monitor = w?.capabilities?.control === false; // explicit only: before a welcome STOP still sends
  $("monitor-alert").hidden = !monitor;
  if (monitor) {
    const how = stopInstruction(w);
    $("monitor-alert").textContent = `관찰 전용 연결 · 이 화면으로 차량을 멈출 수 없습니다 · ${how}`;
    $("nostop-how").textContent = how;
  }
  $("draft").hidden = w?.backend !== "mock";
  for (const id of ["stop", "stop2"]) {
    const b = $(id);
    b.classList.toggle("nostop-btn", monitor);
    b.querySelector("b").textContent = monitor ? "정지 불가" : "STOP";
    b.querySelector("small").textContent = monitor ? "이 연결은 관찰 전용" : "편의 정지 · 비상정지 아님";
  }
  $("lease").disabled = monitor;
  $("lease").title = monitor ? "관찰 전용 연결입니다" : "";
  $("tab-tele").disabled = !prof.teleop; // monitor only: nothing to steer with
  for (const [id, be] of [["be-real", "real"], ["be-isaac", "isaac"], ["be-mock", "mock"]]) $(id).setAttribute("aria-pressed", String(w?.backend === be));
  if (!st) {
    $("m-open").disabled = true;
    $("mission-gate").textContent = ""; // an old session's recovery hint (Codex U30 review round 2 P3)
    $("reloc-banner").hidden = true; // B-P2c: an old session's relocalization does not stay either
    $("pose-banner").hidden = true; // nor an old session's unconfirmed position (Codex 2c P3)
    $("why-banner").hidden = true; // nor an old session's fault line and its clear button (Codex why r1 P3)
    const bench = m.bench?.visible ? m.session.benchState : null;
    if (bench) {
      // the bench console has no vehicle state: its own stream says the mode and the board's
      $("mode").dataset.m = bench.mode ?? "NONE";
      $("mode-code").textContent = bench.mode ?? "—";
      $("mode-ko").textContent = `벤치 · 보드 ${bench.board?.mode ?? "—"}`;
    } else if (m.session.realStatus?.mode) {
      const mode = shownMode(m.session.realStatus); // the operating run: its mode comes with real_status
      $("mode").dataset.m = mode;
      $("mode-code").textContent = mode;
      $("mode-ko").textContent = MODE_KO[mode] ?? mode;
    } else {
      // no state and no bench stream: the page's own waiting words (a bench session's words never stay, round 4 P2-2)
      $("mode").dataset.m = "PAUSED";
      $("mode-code").textContent = "—";
      $("mode-ko").textContent = m.hub?.status?.child?.stuck ? STUCK_KO : "연결 중";
    }
    renderSession(m, null, lease, prof, monitor); // a new session's welcome before its first state: nothing old stays
    return;
  }

  const mode = st.mode; // null: no arbiter behind this connection (monitor only)
  $("mode").dataset.m = mode ?? "NONE";
  $("mode-code").textContent = mode ?? "—";
  $("mode-ko").textContent = mode ? MODE_KO[mode] ?? mode : "판정 없음";
  const sk = stopKind(st.stop_kind);
  chip($("stop-kind"), sk.level, sk.label);
  const rearm = rearmState(st, lease);
  $("rearm").hidden = !rearm.shown;
  $("rearm").disabled = !rearm.enabled;
  $("rearm").title = rearm.why;
  $("rearm").textContent = rearm.why && lease ? `재무장 · ${rearm.why}` : "재무장";
  // the S6 bridge's wall escape (standing-direction-rule design 4.1): only while the vehicle offers it
  const esc = escapeState(st, lease);
  $("escape").hidden = !esc.shown;
  $("escape").disabled = !esc.enabled;
  $("escape").textContent = esc.label || "벽 앞 탈출";
  $("escape").title = esc.hint;
  $("escape-run").hidden = !esc.running;
  $("escape-run").textContent = esc.running;
  $("l-peers").textContent = monitor
    ? "알 수 없음 · 이 연결은 조종 권한을 다루지 않습니다"
    : `${st.lease?.holder ? (lease ? "이 기기(조종)" : "다른 기기(조종)") : "조종 기기 없음"} · 관찰 ${st.lease?.observers ?? 0}대${st.lease?.reserved_until_s ? ` · 재연결 대기 ${st.lease.reserved_until_s.toFixed(1)} s` : ""}`;
  $("l-ttl").textContent = monitor ? "해당 없음 · 이 연결은 명령을 보내지 않습니다" : "0.30 s · 차량 시계 (잠정)";
  $("l-policy").textContent = monitor ? "이 연결과 무관 · 차량 쪽 동작은 이 화면이 알 수 없습니다" : "자동 주행은 계속 · 수동 조종은 만료로 정지";

  // badges
  badge($("b-lease"), lease ? "ok" : st.lease?.holder ? "warn" : "", monitor ? "모름" : lease ? "이 기기" : st.lease?.holder ? "다른 기기" : "없음");
  badge($("b-mode"), MODE_CLS[mode] ?? "", mode ? MODE_KO[mode] ?? mode : "판정 없음");
  const mi = st.mission;
  const [mcls, mko] = mi ? STATUS[mi.status] ?? ["", mi.status] : ["", monitor ? "모름" : "작업 없음"];
  badge($("b-work"), mcls, mko);
  const sl = slamLabel(m.session.state); // contract 6: absent = online mapping or not known
  $("b-slam").textContent = sl.text;
  $("b-slam").title = sl.title;
  // the unconfirmed position check (plan 2026-11-02-unconfirmed-runner 4): what is locked and the reverse left
  const band = poseBand(poseCheckOf(st));
  $("pose-banner").hidden = !band;
  if (band) {
    $("pose-text").textContent = band.text;
    $("pose-banner").title = band.title;
    $("pose-banner").classList.toggle("bad", band.tone === "bad");
  }
  // the vehicle-side F1 block (plan 2026-11-08 2.4): an operator-placed start, for the whole session
  const startB = startBand(st);
  $("start-banner").hidden = !startB;
  if (startB) {
    $("start-text").textContent = startB.text;
    $("start-banner").title = startB.title;
  }
  // B-P2c: the start relocalization over the map, with the retry the operator may ask for
  const reloc = monitor ? null : relocOf(st);
  $("reloc-banner").hidden = !reloc;
  if (reloc) {
    const sum = relocSummary(reloc);
    const act = relocActions(reloc, lease);
    $("reloc-text").textContent = sum.text;
    $("reloc-banner").title = sum.title;
    $("reloc-retry").hidden = !["awaiting_pick", "reloc_failed", "stopped", "place_preview"].includes(reloc.state);
    $("reloc-retry").disabled = !act.retry.enabled;
    const epoch = m.session.generations?.session_epoch;
    const placing = placeActions(reloc, lease, m.bayChecked, epoch);
    $("reloc-why").textContent = !act.retry.enabled ? act.retry.why
      : reloc.state === "place_preview" && placing.confirmWhy ? `화살표가 차의 앞입니다 · ${placing.confirmWhy}`
      : reloc.state === "place_preview" ? "화살표가 차의 앞입니다 · 미리보기 확정을 두 번 눌러 정합니다"
      : act.pick ? "후보를 두 번 눌러 확정" : "";
    // one button per candidate (two at one place with other headings both reachable); rebuilt when the set changes
    const buttons = candidateButtons(reloc, act);
    const armed = m.armedCandidate ?? null;
    const sig = JSON.stringify([buttons, armed]);
    const holder = $("reloc-cands");
    if (holder.dataset.sig !== sig) {
      holder.dataset.sig = sig;
      holder.replaceChildren(...buttons.map((b) => {
        const el = document.createElement("button");
        el.type = "button";
        el.className = "btn";
        el.dataset.candidate = String(b.index);
        el.textContent = armed === b.index ? `${b.label} · 한 번 더` : b.label;
        el.disabled = !b.enabled;
        el.setAttribute("aria-pressed", String(armed === b.index));
        return el;
      }));
    }
    // F1 (plan 2026-10-31-operator-placed-start 1.2): place on the map, send the placed pose, confirm the preview
    const place = placeActions(reloc, lease, m.bayChecked, epoch);
    if (!place.place.enabled) {
      m.placeMode = false;
      m.placeGhost = null;
    }
    const showPlace = ["awaiting_pick", "reloc_failed", "place_preview"].includes(reloc.state);
    $("reloc-place").hidden = !showPlace;
    $("reloc-place").disabled = !place.place.enabled;
    $("reloc-place").title = place.place.why;
    $("reloc-place").setAttribute("aria-pressed", String(Boolean(m.placeMode)));
    $("reloc-place-send").hidden = !(m.placeMode && m.placeGhost);
    $("reloc-confirm").hidden = reloc.state !== "place_preview";
    $("reloc-confirm").disabled = !place.confirm;
    // the bay check (lead 2026-10-31): shown while a preview needs it, cleared for a new preview
    $("reloc-bay").hidden = !place.bayCheck;
    $("reloc-bay-check").checked = place.bayCheck && m.bayChecked === bayCheckKey(reloc, epoch);
  } else {
    m.placeMode = false;
    m.placeGhost = null;
  }

  // progress strip and destination
  const prog = $("d-progress");
  const active = mi && ["accepted", "preparing", "running", "paused", "held", "resuming", "recovering"].includes(mi.status);
  if (mi) {
    const ph = PHASES.find(([en]) => en === mi.phase);
    $("req-status-line").textContent = `${mko}${ph && mi.status !== "done" ? ` · ${ph[1]}` : ""}${mi.reason ? ` · ${mi.reason}` : ""}`;
    prog.dataset.tone = mcls;
    const pct = missionProgress(mi);
    $("d-prog-fill").style.width = `${(pct * 100).toFixed(1)}%`;
    $("d-prog-pct").textContent = `${route(mi)}${Math.round(pct * 100)}%`;
  } else {
    $("req-status-line").textContent = monitor ? "작업 정보 없음 · 관찰 전용 연결" : "진행 중인 작업 없음";
    prog.dataset.tone = "";
    $("d-prog-fill").style.width = "0";
    $("d-prog-pct").textContent = "";
  }
  $("d-dest").textContent = currentDestination(mi) ?? (monitor ? "알 수 없음 (관찰 전용)" : "지정된 목적지 없음");
  renderSession(m, st, lease, prof, monitor);

  // mission
  const why = blockReason({ state: st, canMission: prof.mission, hasLease: lease, mode, mission: mi });
  const ready = $("ready-line");
  ready.className = `ready ${why ? "warn" : "ok"}`;
  ready.querySelector("span").textContent = why ?? "작업을 받을 수 있습니다";
  $("m-open").disabled = Boolean(why);
  // a recovery is paused, not cancelled (persistent console plan D4)
  $("m-pause").disabled = !lease || !mi || !["running", "recovering"].includes(mi.status);
  // the mission now is a recovery: paused or resuming too, never a new mission still in its old phase (D4)
  const recovery = Boolean(mi && (String(mi.phase || "").startsWith("recover_") || mi.phase === "clear_out")
    && ["recovering", "paused", "resuming", "held"].includes(mi.status));
  $("m-cancel").title = recovery ? "복구 중에는 취소 대신 일시정지합니다" : "";
  const resume = resumeState({ state: st, mission: mi, hasLease: lease });
  $("m-resume").disabled = !resume.enabled;
  $("m-resume").title = resume.why || resume.hint;
  $("mission-gate").textContent = resume.hint;  // visible on a touch screen too (no hover)
  $("m-cancel").disabled = !lease || !active || recovery;
  if (mi) {
    $("req-id").textContent = `${mi.mission_id}${mi.pallet_id ? ` · ${mi.pallet_id} → ${mi.destination_id ?? "?"}` : ""}`;
    chip($("req-status"), mcls, mi.reason ? `${mko} · ${mi.reason}` : mko);
    const sub = subtaskOf(mi.phase);
    const ph = PHASES.find(([en]) => en === mi.phase);
    $("cur-step").textContent = mi.status === "done" ? "완료" : `${sub >= 0 && sub < 4 ? `${String(sub + 1).padStart(2, "0")} · ` : ""}${ph ? ph[1] : mi.phase}`;
  } else {
    $("req-id").textContent = "요청 없음";
    chip($("req-status"), "", "—");
    $("cur-step").textContent = "—";
  }
  const key = mi ? `${mi.mission_id}:${mi.phase}:${mi.status}` : "none";
  if (key !== m.cache.phaseKey) {
    m.cache.phaseKey = key;
    const idx = mi ? PHASES.findIndex(([en]) => en === mi.phase) : -1;
    $("phases").innerHTML = PHASES.map(([en, ko], i) => {
      let cls = "";
      if (mi && (i < idx || mi.status === "done")) cls = "done";
      else if (mi && i === idx) cls = `cur${["paused", "held"].includes(mi.status) ? " held" : ""}`;
      return `<li class="${cls}" title="${en}"><i class="tick"></i><span>${ko}</span></li>`;
    }).join("");
  }
  const steps = resumeSteps(mi?.resume_steps);
  $("resume-steps").hidden = !steps;
  if (steps) {
    $("resume-steps").innerHTML = steps
      .map((s) => `<li class="${esc(s.result)}"><span class="mark">${s.result === "ok" ? "✓" : s.result === "failed" ? "✕" : "…"}</span><span>${esc(STEP_KO[s.name] ?? s.name)}${s.reason ? `<small>${esc(s.reason)}</small>` : ""}</span></li>`)
      .join("");
  }
  const forbidden = st.teleop_forbidden_reason;
  $("forbid").hidden = !forbidden || forbidden === "stopped_locked";
  $("forbid-reason").textContent = forbidText(forbidden);
  $("recover").disabled = !lease || mode === "STOPPED";

  // position and readouts
  const pose = st.pose;
  $("r-x").textContent = pose ? pose.x_m.toFixed(3) : "—";
  $("r-y").textContent = pose ? pose.y_m.toFixed(3) : "—";
  $("r-yaw").textContent = pose ? deg(pose.yaw_rad) : "—";
  $("d-frame").textContent = pose ? `${pose.frame ?? "map"} · 보정 ${pose.correction_version ?? "—"}` : "위치 없음";
  $("r-v").textContent = Number.isFinite(st.rear_axle_speed_mps) ? st.rear_axle_speed_mps.toFixed(2) : "—";
  $("r-st").textContent = st.steering_rad ? deg(st.steering_rad[0]) : "—";
  $("r-lift").textContent = Number.isFinite(st.lift_m) ? Math.round(st.lift_m * 1000) : "—";
  // battery plan 3: shown only where the back end sends it (the real teleop bridge); low is a colour, never a stop
  const bat = st.battery;
  const batEl = $("bat-chip");
  const batView = batteryChip(bat, batEl.dataset.low === "1");
  batEl.hidden = !batView;
  if (batView) {
    chip(batEl, batView.tone, batView.text);
    batEl.title = batView.title;
    batEl.dataset.low = batView.low ? "1" : "";
    $("r-bat-state").textContent = batView.text.replace("배터리 ", "");
  }
  $("ro-bat").hidden = !bat;
  if (bat) {
    $("r-bat").textContent = Number.isFinite(bat.v) ? bat.v.toFixed(1) : "—";
    $("r-bat-note").textContent = bat.measured ? "배터리" : "배터리(추정 환산)";
  }
  $("r-load").textContent = st.load?.state === "loaded" ? `적재 · ${st.load.pallet_id ?? "팔레트 모름"}` : st.load?.state === "empty" ? "없음" : "측정 안 됨";
  $("r-permit").textContent = permitText(st.permit, st.teleop_forbidden_reason);
  $("r-cmd").textContent = st.command && st.applied ? `${st.command.speed_mps.toFixed(2)} → ${st.applied.speed_mps.toFixed(2)} m/s` : "—";
  if (m.chassis) $("r-radius").textContent = m.chassis.model_turning_radius_m.toFixed(2);
  $("r-phase-t").textContent = mi && Number.isFinite(mi.phase_elapsed_s) ? `${mi.phase_elapsed_s.toFixed(1)} s (일시정지 동안 멈춤)` : "—";
  const fr = st.freshness || {};
  const parts = [["격자", fr.grid_free_age_s], ["스캔", fr.scan_age_s], ["SLAM 보정", fr.slam_correction_age_s], ["근접 관측", fr.near_obs_age_s]];
  $("r-fresh").textContent = parts.map(([k, v]) => `${k} ${v === null || v === undefined ? "측정 안 됨" : `${v.toFixed(1)} s`}`).join(" · ");
  $("r-still").textContent = st.stopped_confirmed ? "정지 확인됨" : "확인 안 됨";
  chip($("loc-chip"), ...poseSourceChip(pose));

  // teleop
  const inTele = mode === "TELEOP";
  const enterStand = inTele ? null : standWhy(st, { waivable: true }); // refused until the truck stands (or waived)
  // plan D14: a state that only lowers may be entered (teleop_allowed), though driving is forbidden there
  const teleopOk = st.teleop_allowed === undefined ? !forbidden : st.teleop_allowed !== false;
  $("t-enter").disabled = !prof.teleop || !lease || inTele || mode === "STOPPED" || !teleopOk || Boolean(enterStand);
  $("t-enter").title = enterStand ?? "";
  $("t-exit").disabled = !lease || !inTele;
  const gate = m.teleop.gate;
  $("t-arm").disabled = !lease || !inTele;
  $("t-arm").textContent = st.armed ? "조종 준비 풀기" : "조종 준비";
  const arm = $("arm-chip");
  if (!inTele) chip(arm, "", "해제됨");
  else if (!st.armed) chip(arm, "warn", "준비 안 됨");
  else if (m.teleop.lastRead?.active) chip(arm, "tel", "조종 중");
  else chip(arm, "acc", "준비됨");
  const live = inTele && st.armed && lease; // an observer never drives
  $("joy").setAttribute("aria-disabled", String(!live));
  const lc = liftControls(st); // plan D14: each direction on its own
  $("lift-up").disabled = !live || !prof.lift || !lc.up;
  $("lift-dn").disabled = !live || !prof.lift || !lc.down;
  $("lift-val").textContent = `${Number.isFinite(st.lift_m) ? Math.round(st.lift_m * 1000) : "—"} / ${lc.limitMm} mm`;
  $("m-direct").setAttribute("aria-pressed", String(gate.mode === "direct"));
  $("m-video").setAttribute("aria-pressed", String(gate.mode === "video"));
  // teleop console (e) design 6: video only while it is offered and watched
  const offered = m.linkWelcome?.capabilities?.teleop_video === true;
  $("m-video").disabled = gate.mode !== "video" && !m.teleop.videoReady;
  $("m-video").title = !offered ? (m.linkWelcome?.capabilities?.teleop_video_off ?? "영상 조종 꺼짐")
    : m.teleop.videoReady ? "" : "카메라 화면이 보이고 영상이 그려져야 합니다";
  const lim = st.limits ?? { forward_mps: 0, reverse_mps: 0, curvature_inv_m: 0, provisional: false };
  const cmd = st.command ?? { speed_mps: 0, curvature_inv_m: 0 };
  const vn = lim.forward_mps ? cmd.speed_mps / lim.forward_mps : 0;
  const sn = lim.curvature_inv_m ? cmd.curvature_inv_m / lim.curvature_inv_m : 0;
  const bar = (el, n) => {
    const x = Math.max(-1, Math.min(1, n));
    el.style.left = x >= 0 ? "50%" : `${50 + x * 50}%`;
    el.style.width = `${Math.abs(x) * 50}%`;
  };
  bar($("b-v"), vn);
  bar($("b-s"), -sn);
  $("b-v-t").textContent = `${cmd.speed_mps.toFixed(2)} m/s`;
  $("b-s-t").textContent = `${cmd.curvature_inv_m.toFixed(2)} 1/m`;
  const note = recoveryNote(st);
  $("limits").textContent = st.limits ? `상한 전진 ${lim.forward_mps.toFixed(2)} · 후진 ${lim.reverse_mps.toFixed(2)} m/s${lim.provisional ? " (잠정)" : ""}${st.drive_allowed === false ? " · 주행 금지" : ""}${note ? ` · ${note}` : ""}` : "상한 —";
  const pr = st.permit?.reason;
  if (!pr) chip($("permit-chip"), "", "허가 판정 없음");
  else chip($("permit-chip"), pr === "ok" ? "ok" : pr.startsWith("occupied") ? "crit" : "warn", pr === "ok" ? "주행 허가 ok" : pr);
  $("input-src").textContent = m.teleop.lastRead ? m.teleop.lastRead.source : "—";

  // camera age (browser-side, for reference only)
  const age = m.camera.lastAt ? (performance.now() - m.camera.lastAt) / 1000 : null;
  $("cam-age").textContent = age === null ? "마지막 프레임 이후 —" : `마지막 프레임 ${age.toFixed(2)} s 전 (브라우저 기준)`;
  const banner = $("cam-banner");
  banner.hidden = !(age !== null && age > videoStaleAfterS(st));
  banner.textContent = "영상이 멈췄습니다 · 영상 조종은 차량이 거부합니다";
  $("cam-meta").textContent = m.camera.frameId ? `frame ${m.camera.frameId}` : "영상 대기 중";
  $("map-meta").textContent = m.grid ? `${Number(m.grid.head.resolution_m.toPrecision(4))} m 격자 · 스캔 ${m.scan ? m.scan.points.length / 2 : 0}점` : "격자 대기 중";
  const notes = [...(st.notes ?? []), ...(m.frameNote ? [m.frameNote] : [])];
  $("notes").hidden = notes.length === 0;
  $("notes").textContent = notes.join(" · ");
  renderWhy(st, m.goto?.top?.() ?? null, m.handBack?.line(st) ?? null);
}

// lead 2026-12-08: the bridge's why (stop_why.py) on top; with nothing wrong, the speed and the applied output while
// armed, else nothing. The fixed guidance goes folded and small below.
function renderWhy(st, gotoTop = null, back = null) {
  // drive to a spot (plan D9): the goto card's reason -- why it stopped or cannot go -- when the bridge names none
  const why = back?.text ? { tone: "wait", text: back.text } : st.why ?? (gotoTop ? { tone: "warn", text: gotoTop } : null);
  const banner = $("why-banner");
  const duty = st.parts?.applied_duty;
  const speed = st.rear_axle_speed_mps;
  const driving = !why && st.armed && st.mode === "TELEOP" ? `주행 중 · 속도 ${Number.isFinite(speed) ? speed.toFixed(2) : "—"} m/s` +
    (Array.isArray(duty) ? ` · 출력 L ${(duty[0] ?? 0).toFixed(2)} R ${(duty[1] ?? 0).toFixed(2)}` : "") : "";
  banner.hidden = !why && !driving;
  banner.dataset.tone = why ? why.tone : "ok";
  $("why-text").textContent = why ? why.text : driving;
  $("why-clear").hidden = !(why && why.clear);
  $("why-go").hidden = !back?.button;
  const g = Array.isArray(st.guidance) ? st.guidance : [];
  $("guidance").hidden = g.length === 0;
  $("guidance-text").textContent = g.join(" · ");
}

const OUTCOME = { done: ["ok", "완료"], failed: ["crit", "실패"], cancelled: ["warn", "취소"], recovery_required: ["crit", "복구 필요"] };

function wallTime(unix) {
  if (!Number.isFinite(unix)) return "";
  const d = new Date(unix * 1000);
  return [d.getHours(), d.getMinutes(), d.getSeconds()].map((v) => String(v).padStart(2, "0")).join(":");
}

// Persistent console plan D13: the scene banner, the results book, the recovery guidance, the advice, the session
// buttons. The vehicle decides; these show what it said and enable a button only when it could be taken.
// The S6 bridge's DEGRADE session (teleop degraded parts plan 2.7): open loop and the cap always, the parts table,
// the operator's off per part; nothing of it outside DEGRADE.
function renderParts(m, st) {
  const rows = partsRows(st?.parts ?? null, st?.speed_estimate ?? null);
  $("parts").hidden = rows.length === 0;
  if (!rows.length) return;
  const cap = capView(st.parts, m.teleop?.lastRead?.driveReleased ?? null, st.degrade_permit ?? null);
  $("parts-cap").textContent = cap.text;
  $("parts-input").textContent = cap.input;
  $("parts-session").textContent = sessionLines(st.parts).join(" · ");
  const input = $("duty-cap");
  if (document.activeElement !== input) input.value = cap.value.toFixed(2); // never under the operator's typing
  const lease = m.session.hasLease;
  $("parts-table").innerHTML = rows.map((r) => `<tr><td>${esc(r.label)}</td><td class="${r.cls}">${esc(r.text)}</td>`
    + `<td>${r.offable ? `<button class="btn" type="button" data-part="${r.part}"${lease ? "" : " disabled"}>`
      + `${r.off ? "켜기" : "끄기"}</button>` : ""}</td></tr>`).join("");
  input.disabled = !lease;
}

// The survey card (survey.js): only while the bridge records a survey. The buttons are rebuilt only when what they
// are changes, so a press is never lost to a redraw between its mouse down and up.
function renderSurvey(m, st) {
  // the 5 s wait belongs to the session whose start this page saw (a restarted bridge starts a new one)
  const started = m.surveyStart && m.surveyStart.epoch === m.session.generations?.session_epoch ? m.surveyStart.at : null;
  const hubSurvey = m.hub?.status?.survey ?? null; // the console hub builds it when its survey settings are on (PR-E)
  const card = surveyCard(st?.survey ?? null, { hasLease: m.session.hasLease, startedAtMs: started,
    nowMs: performance.now(), pending: Boolean(m.surveyPending), hubBuild: Boolean(hubSurvey && !hubSurvey.problem) });
  $("survey").hidden = !card.visible;
  if (!card.visible) return;
  const chip = $("survey-state");
  chip.textContent = card.text;
  chip.className = `chip ${card.cls}`;
  $("survey-folder").textContent = card.folder;
  const wait = $("survey-wait");
  wait.hidden = card.wait === null;
  wait.textContent = card.wait ?? "";
  const hint = $("survey-hint");
  hint.hidden = !card.hint;
  hint.textContent = card.hint ?? "";
  const key = JSON.stringify(card.buttons);
  const box = $("survey-buttons");
  if (box.dataset.key !== key) {
    box.dataset.key = key;
    box.innerHTML = card.buttons.map((b) => `<button class="btn" type="button" data-survey="${esc(b.kind)}"`
      + `${b.mark ? ` data-mark="${esc(b.mark)}"` : ""}${b.kind === "hub_build" ? ` data-folder="${esc(card.folder)}"` : ""}`
      + `${b.enabled ? "" : " disabled"}>${esc(b.label)}</button>`).join("");
  }
  $("survey-counts").textContent = card.counts;
  const explorer = $("survey-explorer");
  explorer.hidden = !card.explorer;
  explorer.className = `notice ${card.explorer?.cls ?? ""}`;
  explorer.textContent = card.explorer?.text ?? "";
  const lease = $("survey-lease");
  lease.hidden = !card.lease || card.buttons.length === 0;
  lease.textContent = card.lease ?? "";
  const problems = $("survey-problems");
  problems.hidden = card.problems.length === 0;
  problems.textContent = card.problems.join(" · ");
  const result = $("survey-result");
  result.hidden = !card.result;
  result.className = `notice ${card.result?.cls ?? ""}`;
  result.textContent = card.result?.text ?? "";
}

function renderSession(m, stIn, lease, prof, monitor) {
  const st = stIn ?? {};
  const damaged = st.scene?.damaged ?? null;
  $("scene-banner").hidden = !damaged;
  if (damaged) $("scene-text").textContent = `${reasonText(damaged.reason).text}${damaged.unix ? ` · ${wallTime(damaged.unix)}` : ""}`;
  const note = $("session-note");
  note.textContent = noteText(m); // the standby's (between runners, contract 6) over the page's own
  note.hidden = !note.textContent;

  const book = m.results;
  // results summary plan D3: drawn with the list, and again when the targets (the pallets' kinds) change
  const sumKey = `${book?.version}|${m.session.targets?.targets_revision ?? ""}`;
  if (book && sumKey !== m.cache.summaryKey) {
    m.cache.summaryKey = sumKey;
    renderSummary(summarize(book, m.session.targets));
  }
  if (book && book.version !== m.cache.resultsVersion) {
    m.cache.resultsVersion = book.version;
    const rows = book.rows();
    $("results-list").innerHTML = rows.length ? rows.map((r) => {
      const [cls, ko] = OUTCOME[r.outcome] ?? ["", r.outcome];
      const why = r.reason ? reasonText(r.reason) : null;
      const advice = adviceText(r.advice);
      const span = Number.isFinite(r.started_s) && Number.isFinite(r.ended_s) ? ` · ${(r.ended_s - r.started_s).toFixed(0)} s` : "";
      return `<li><span class="chip ${cls}">${esc(ko)}</span><span class="what">#${r.seq} ${esc(r.pallet_id ?? "?")} → ${esc(destinationLabel(r.destination_id ?? "?"))}</span><span class="when">${esc(wallTime(r.ended_unix))}${span}${r.map_id ? ` · <span class="mono" title="지도 ${esc(r.map_id)}">지도 ${esc(String(r.map_id).slice(0, 8))}</span>` : ""}</span>${why ? `<span class="why">${esc(why.text)}${why.text !== why.code ? ` <span class="mono">(${esc(why.code)})</span>` : ""}</span>` : ""}${advice ? `<span class="advice">${esc(advice)}</span>` : ""}${r.record_error ? `<span class="why">기록 파일을 쓰지 못함 · ${esc(r.record_error)}</span>` : ""}</li>`;
    }).join("") : '<li class="hint">아직 끝난 미션이 없습니다</li>';
    $("results-older").textContent = [
      // results summary plan D3 (Codex round 3): no promise that the files hold them -- writing is asynchronous
      book.older ? `앞선 ${book.older}건은 현재 목록에 없습니다` : "",
      book.recordErrorsOlder ? `목록 밖 결과의 기록 실패 ${book.recordErrorsOlder}건(실행 로그에 있음)` : "",
    ].filter(Boolean).join(" · ");
  }

  const guide = recoveryGuide(st);
  const g = $("recovery-guide");
  g.hidden = !guide;
  if (guide) g.innerHTML = `<b>수동 복구 · ${esc(guide.next)}</b><br>${guide.notes.map(esc).join(" · ")}${guide.permit ? `<br>${esc(guide.permit)}` : ""}`;
  // the advice of the last result, while no newer mission runs (it is from the pose at that failure)
  const last = st.last_result;
  const active = st.mission && MISSION_ACTIVE.includes(st.mission.status);
  const advice = !active && last?.advice ? adviceText(last.advice) : null;
  const a = $("advice-line");
  a.hidden = !advice;
  if (advice) a.textContent = `${advice}${st.permit?.reason ? ` · 현재 구동 허가: ${permitText(st.permit, st.teleop_forbidden_reason)}` : ""}`;

  const caps = m.session.welcome?.capabilities ?? {};
  const btn = sessionButtons(st, { hasLease: lease && !monitor && prof.control, caps });
  for (const [id, kind, b, whyId] of [["s-end", "session_end", btn.end, "s-end-why"], ["s-reset", "sim_reset", btn.reset, "s-reset-why"], ["scene-reset", "sim_reset", btn.reset, null]]) {
    const el = $(id);
    el.hidden = !b.shown;
    const armed = m.confirm?.pending(m.confirmKey?.(kind), performance.now());
    el.disabled = !b.enabled;
    el.dataset.confirm = armed ? "armed" : "";
    el.textContent = armed ? (kind === "sim_reset" ? "정말 초기화? (5 s)" : "정말 종료? (5 s)") : (kind === "sim_reset" ? "장면 초기화" : "세션 종료");
    el.title = b.why;
    if (whyId) $(whyId).textContent = b.why;
    if (!b.enabled && armed) m.confirm.cancel(); // the condition broke: the confirm is gone
  }
  if (m.queue) renderQueue(m, stIn, lease && !monitor && prof.control);
}

function presetButtons(w, control) {
  return w.presets.map((p) => {
    const s = w.presetStatus(p);
    return `<span class="preset"><button type="button" data-preset="${esc(p.preset_id)}" ${s.usable ? "" : "disabled"} title="${esc(s.usable ? "대기열 끝에 넣기" : s.reason)}">${esc(p.label)}</button><button type="button" class="x" data-unpreset="${esc(p.preset_id)}" ${control ? "" : "disabled"} title="${control ? "저장된 운반 지우기" : "조종 권한이 있는 탭에서만 지울 수 있습니다"}" aria-label="${esc(p.label)} 지우기">✕</button></span>`;
  }).join("");
}

// Mission queue plan D9: the queue's run state and why it stopped, its buttons, the saved transports, the items and
// what finished. The list is drawn again only when something in it changed (its buttons stay under the pointer).
function renderQueue(m, st, control) {
  const w = m.queue;
  const q = w.queue;
  const running = q.run === "running";
  const uncertain = q.items.some((it) => it.uncertain);
  chip($("q-run"), running ? "acc" : q.items.length ? "warn" : "", running ? "실행 중" : "멈춤");
  $("queue").dataset.stopped = String(!running && q.items.length > 0);
  const blocked = !running && /^자동 선택 실패/.test(q.stopReason ?? "") ? blockedText(q.lastPickBlocked) : "";
  $("q-why").textContent = running
    ? (q.phase === "submitting" ? "제출 중" : q.phase === "in_mission" ? `진행 중 ${q.current?.mission_id ?? ""}`
      : q.phase === "start_retry" ? `시작 직후 서 있음 확인 뒤 1회 재제출 · ${q.startRetry?.standSince == null ? "차가 서기를 기다리는 중" : "서 있음 1 s 확인 중"}`
      : q.phase === "picking" ? "자동 선택 중 · 차량에 다음 팔레트를 묻는 중"
      : q.phase === "picked" ? `자동 선택: ${q.held?.pallet_id} → ${destinationLabel(q.held?.destination_id ?? "?")} · 제출 조건 기다리는 중`
      : "다음 항목 조건 기다리는 중")
    : `멈춤 — ${queueStopText(q.stopReason)}${blocked ? ` (${blocked})` : ""}${uncertain ? " · 불확실 항목을 먼저 정리하세요" : ""}`;
  // CT-2: the one auto item, when the vehicle can pick
  const autoBtn = $("q-auto");
  autoBtn.hidden = !w.canAuto;
  autoBtn.disabled = q.items.some((it) => it.kind === "auto");
  const save = $("q-save");
  save.hidden = !w.saveNote;
  save.textContent = w.saveNote ?? "";

  const now = performance.now();
  for (const [id, kind, ok, idle, armedText] of [
    ["q-resume", "queue_resume", !running && q.items.length > 0 && !uncertain && control, "재개", "정말 재개? (5 s)"],
    ["q-clear", "queue_clear", q.items.some((it) => !(q.current && q.current.item_id === it.item_id)), "비우기", "정말 비우기? (5 s)"],
  ]) {
    const el = $(id);
    const armed = m.confirm?.pending(m.confirmKey?.(kind), now);
    el.disabled = !ok;
    el.dataset.confirm = armed ? "armed" : "";
    el.textContent = armed ? armedText : idle;
    if (!ok && armed) m.confirm.cancel();
  }
  $("q-resume").title = running ? "" : `멈춘 이유: ${q.stopReason ?? "—"}`; // the code itself, for the record
  $("q-stop").disabled = !running;
  // the queue stops; a mission on its way goes on to its end and nothing more goes out (agy CT-2: say so)
  $("q-stop").title = "대기열만 멈춥니다 · 진행 중인 미션은 끝까지 가고 다음 미션은 내지 않습니다";

  const mi = st?.mission && MISSION_ACTIVE.includes(st.mission.status) ? st.mission : null;
  const key = [w.version, m.session.targets?.targets_revision, st?.load?.state, st?.load?.pallet_id, control,
               mi?.mission_id, mi?.status, q.phase].join("|");
  // the saved transports are drawn again only when they or their usability change: a queue change does not take
  // a button away from under the pointer
  const presetKey = w.presets.map((p) => `${p.preset_id}:${w.presetStatus(p).usable}`).join(",") + `|${control}`;
  if (presetKey !== m.cache.presetKey) {
    m.cache.presetKey = presetKey;
    $("q-presets").innerHTML = presetButtons(w, control);
  }
  if (key === m.cache.queueKey) return;
  m.cache.queueKey = key;

  const vehicleNow = mi ? ` · 차량 진행 중: ${mi.mission_id} ${STATUS[mi.status]?.[1] ?? mi.status}` : "";
  const items = q.items.length ? q.items.map((it, i) => {
    const cur = q.current && q.current.item_id === it.item_id;
    const isAuto = it.kind === "auto";
    const front = i === 0;
    let state = "대기";
    if (cur) state = q.phase === "submitting" ? `제출 중 · ${q.current.pallet_id} → ${q.current.destination_id}` : `진행 중 ${q.current.mission_id ?? ""}${isAuto ? ` · ${q.current.pallet_id} → ${q.current.destination_id}` : ""}${mi && mi.mission_id === q.current.mission_id ? ` · ${STATUS[mi.status]?.[1] ?? mi.status}` : ""}`;
    else if (it.uncertain) {
      const which = isAuto && it.uncertain_pallet_id ? ` · ${it.uncertain_pallet_id} → ${it.uncertain_destination_id}` : "";
      state = `불확실 — 냈지만 결과를 모릅니다${which}${it.maybe ? ` (미션 ${it.maybe.mission_id})` : ""}${vehicleNow}`;
    } else if (front && q.phase === "start_retry") state = "시작 직후 서 있음 확인 뒤 1회 재제출";
    else if (isAuto && front && q.phase === "picking") state = "자동 선택 중";
    else if (isAuto && front && q.phase === "picked") state = `자동 선택: ${q.held?.pallet_id} → ${q.held?.destination_id}`;
    else if (isAuto) {
      const parts = [`옮긴 ${it.moved ?? 0}건`];
      if (q.lastPick?.plan?.length) parts.push(`마지막 추천의 남은 계획 ${q.lastPick.plan.length}건`);
      state = `대기 · ${parts.join(" · ")}`;
    }
    const id = esc(it.item_id);
    // an auto item's uncertain mark is on one submit: "확인하고 계속" clears it, the item goes on (CT-2 C4)
    const acts = cur || (isAuto && front && (q.phase === "picking" || q.phase === "picked")) ? "" : it.uncertain
      ? (isAuto
        ? `<button type="button" data-act="drop" data-id="${id}">자동 항목 지우기</button><button type="button" data-act="clear" data-id="${id}">확인하고 계속</button>`
        : `<button type="button" data-act="drop" data-id="${id}">지우기</button><button type="button" data-act="resubmit" data-id="${id}">다시 내기</button>`)
      : `<button type="button" data-act="up" data-id="${id}" aria-label="위로" ${i === 0 ? "disabled" : ""}>↑</button><button type="button" data-act="down" data-id="${id}" aria-label="아래로" ${i === q.items.length - 1 ? "disabled" : ""}>↓</button><button type="button" data-act="del" data-id="${id}" aria-label="지우기">✕</button>`;
    const what = isAuto ? esc(it.label ?? "남은 팔레트 전부") : `${esc(it.pallet_id ?? "?")} → ${esc(destinationLabel(it.destination_id ?? "?"))}`;
    return `<li class="${it.uncertain ? "uncertain" : ""}${isAuto ? " auto" : ""}"><span class="n">${i + 1}</span><span class="what${isAuto ? "" : " mono"}">${what}</span><span class="acts">${acts}</span><span class="st">${esc(state)}</span></li>`;
  }).join("") : '<li class="hint">비어 있음 · 저장된 운반을 누르거나 작업 지정 창에서 넣으세요</li>';
  // the same list is not drawn again: its buttons keep their focus and a click in progress
  if (items !== m.cache.queueItems) {
    m.cache.queueItems = items;
    $("q-items").innerHTML = items;
  }

  const c = q.counts;
  const recent = q.finished.slice(0, 3).map((f) => {
    const [, ko] = OUTCOME[f.outcome] ?? ["", f.outcome];
    const why = f.reason ? ` (${reasonText(f.reason).text})` : "";
    return `${f.pallet_id ?? f.item?.pallet_id ?? "?"} → ${f.destination_id ?? f.item?.destination_id ?? "?"} ${ko}${why}`;
  });
  $("q-done").textContent = c.done + c.failed + c.cancelled
    ? `끝낸 항목: 완료 ${c.done} · 실패 ${c.failed} · 취소 ${c.cancelled}${recent.length ? ` — 최근 ${recent.join(", ")}` : ""}`
    : "";
}

// Status panel plan D4: the status rows (a row is drawn again only when it changed), the menu badge and the alarm
// list (drawn again when the book changes).
const LEVEL_KO = { ok: "정상", warn: "주의", crit: "위험", unknown: "모름", off: "해당 없음" };
const NOTE_KO = { 복구: "복구", "해당 없어짐": "해당 없어짐", "관측 종료": "관측 종료", "새 세션": "새 세션" };

function clock(unix) {
  return Number.isFinite(unix) ? wallTime(unix) : "—";
}

function renderHealth(m) {
  const box = $("health-rows");
  for (const row of m.health.rows) {
    let el = box.querySelector(`[data-key="${row.key}"]`);
    if (!el) {
      el = document.createElement("div");
      el.className = "hrow";
      el.dataset.key = row.key;
      box.append(el);
    }
    const html = `<i title="${esc(LEVEL_KO[row.level] ?? row.level)}"></i><b>${esc(row.label)}</b><span class="val">${esc(row.value)}</span>${row.detail ? `<span class="det">${esc(row.detail)}</span>` : ""}`;
    if (el.dataset.level !== row.level) el.dataset.level = row.level;
    if (el.dataset.html !== html) {
      el.dataset.html = html;
      el.innerHTML = html;
    }
  }

  const b = alarmBadge(m.alarms);
  const bd = $("health-badge");
  bd.hidden = !b.count && !b.dot;
  bd.textContent = b.count ? String(b.count) : "";
  bd.dataset.level = b.level ?? "none";
  bd.dataset.dot = String(b.dot);
  bd.title = [b.count ? `열린 경보 ${b.count}건` : "", b.dot ? "보지 못한 위험 경보가 있었습니다" : ""].filter(Boolean).join(" · ");

  if (m.cache.alarmsVersion === m.alarms.version && m.cache.alarmsBook === m.alarms) return;
  m.cache.alarmsVersion = m.alarms.version;
  m.cache.alarmsBook = m.alarms;
  const open = m.alarms.alarms.filter((a) => a.cleared_unix === null);
  const closed = m.alarms.alarms.filter((a) => a.cleared_unix !== null);
  const item = (a) => {
    const live = a.cleared_unix === null;
    const span = live ? "진행 중" : `${clock(a.opened_unix)}–${clock(a.cleared_unix)} (${Math.max(0, a.cleared_unix - a.opened_unix).toFixed(0)} s)`;
    const peak = a.peak_text && a.peak_text !== a.text ? ` · 가장 나빴을 때: ${a.peak_text}` : "";
    const why = live ? "" : `<span class="why">닫힘: ${esc(NOTE_KO[a.cleared_note] ?? a.cleared_note ?? "—")}</span>`;
    return `<li class="${live ? `open ${a.level}` : ""}"><span class="chip ${a.level}">${esc(LEVEL_KO[a.level])}</span><span class="what">${esc(a.label)} · ${esc(a.text)}${esc(peak)}</span><span class="when">${live ? `${esc(clock(a.opened_unix))} · ` : ""}${esc(span)}</span>${why}</li>`;
  };
  $("alarm-list").innerHTML = open.length || closed.length ? [...open, ...closed].map(item).join("") : '<li class="hint">경보 없음</li>';
}

// Results summary plan D3: one line over the results list and the details under it; the scope is always said.
const pct = (r) => (r ? `${Math.round(r.rate * 100)} % (${r.of}건)` : "—");
const secsOf = (d) => (d ? `중앙값 ${d.median.toFixed(0)} s · 최대 ${d.max.toFixed(0)} s (${d.n}건)` : "—");

function renderSummary(s) {
  const box = $("results-summary");
  box.hidden = s.listed === 0;
  if (s.listed === 0) return;
  const c = s.counts;
  const outcomes = [`완료 ${c.done}`, `실패 ${c.failed}`, `취소 ${c.cancelled}`, `복구 필요 ${c.recovery_required}`]
    .concat(c.other ? [`그 밖 ${c.other}`] : []).join(" · ");
  $("sum-line").textContent = `${outcomes} — 완료율 ${pct(s.doneRate)} · 취소 제외 ${pct(s.doneRateNoCancel)} · 완료 경과 ${s.durations.done ? `중앙값 ${s.durations.done.median.toFixed(0)} s` : "—"}`;
  const scope = [
    `이 세션(epoch ${s.epoch ?? "—"})만 · 결과 ${s.total}건${s.older ? ` 중 최근 ${s.listed}건 집계` : " 집계"}`,
    "세션이 바뀌면 처음부터 셉니다(장면 초기화 포함) — 세션을 넘는 누적이 아닙니다",
    s.older ? `앞선 ${s.older}건은 현재 목록에 없어 집계에서 제외됩니다` : "",
  ].filter(Boolean);
  const reasons = s.reasons.length
    ? `<table class="sum-table"><thead><tr><th>설명(완료가 아닌 결과)</th><th>건수</th></tr></thead><tbody>${s.reasons.map((r) => `<tr><td>${esc(r.text)}${r.codes.length && !(r.codes.length === 1 && r.codes[0][0] === r.text) ? `<small class="mono">${r.codes.map(([code, n]) => `${esc(code)} ×${n}`).join(" · ")}</small>` : ""}</td><td class="mono">${r.count}</td></tr>`).join("")}</tbody></table>`
    : '<p class="hint">완료가 아닌 결과가 없습니다</p>';
  const pallets = `<table class="sum-table"><thead><tr><th>팔레트</th><th>완료 / 전체</th></tr></thead><tbody>${s.pallets.map((p) => `<tr><td>${esc(p.pallet_id ?? "모름")}${p.kind ? ` · ${esc(palletKindLabel(p.kind))}` : ""}</td><td class="mono">${p.done} / ${p.total}</td></tr>`).join("")}</tbody></table>`;
  $("sum-detail").innerHTML = `
    <p class="hint">완료율은 표시된 종료 결과 중 완료 비율입니다(취소·복구 필요·준비 중 일시정지로 끝난 실패 포함, 진행 중 미션과 거부된 요청 제외). 취소 제외는 운용자 취소를 분모에서 뺀 값입니다.</p>
    <h4>설명별 건수</h4>${reasons}
    <h4>팔레트별</h4>${pallets}
    <h4>경과 시간</h4>
    <p class="sum-dur">완료: ${esc(secsOf(s.durations.done))}<br>그 밖: ${esc(secsOf(s.durations.notDone))}${s.noDuration ? `<br>계산 불가 ${s.noDuration}건(시각 없음 또는 유효하지 않은 구간)` : ""}</p>
    <p class="hint">제출 수락부터 끝날 때까지의 경과입니다(준비·계획 대기·일시정지 포함, 주행 시간이 아님). 차량 시계 기준이라 시뮬레이션 배속이 1보다 작으면 벽시계로는 더 깁니다.</p>
    ${s.recordErrors || s.recordErrorsOlder ? `<p class="hint">기록 파일 실패: 목록 안 ${s.recordErrors}건 · 목록 밖 ${s.recordErrorsOlder}건</p>` : ""}
`;
  $("sum-scope").innerHTML = scope.map(esc).join("<br>"); // always shown, outside the folded details (Codex round 3)
}
