// The console hub's mode bar on the page (plan docs/plans/2026-12-10-console-hub.md, PR-2). Drawn only when
// GET /hub/status answers the hub's status, so a page without a hub (mock vehicle, Isaac live, gateway) is unchanged.
// The bar's state comes from /hub/api, which pushes the status on every change; a closed socket (the hub restarting)
// is opened again every 2 s.

import { firmwareChoices, handoverText, hubReplyText, hubRequest, hubView, surveyFlow, surveyVariant } from "./hub.js";

const $ = (id) => document.getElementById(id);
const RETRY_MS = 2000;

// The new console's hand-over gate beside the bar (bench_state.handover); nothing while no hub bar is drawn.
export function hubGate(h) {
  const el = $("hub-gate");
  if (!el || $("hub-bar").hidden) return;
  const v = handoverText(h);
  el.hidden = !v;
  if (v) {
    el.textContent = v.text;
    el.dataset.tone = v.tone;
  }
}

// ``onEntered(mode, current)``: a switch this page asked went through (the bench panel opens, so its own free-lease
// take runs -- one press, plan r1 P2-4; Codex PR-2 r1 P2-4). ``current()`` stays true only while no later switch began
// (the hub's epoch is the one that switch left), so another tab's switch cancels it (Codex PR-2 r2 P2-1). A console
// reported late (start limit) but still running keeps the intent until it listens (r2 P2-2).
export async function startHub({ clientId, leaseId, log = () => {}, onEntered = () => {} }) {
  let res;
  try {
    res = await fetch("/hub/status", { cache: "no-store" });
  } catch {
    return null;
  }
  if (!res.ok) return null;
  let first;
  try {
    first = await res.json();
  } catch {
    return null;
  }
  if (!first || first.t !== "hub_status") return null;
  let st = first;
  let ws = null;
  let seq = 0;
  let live = false; // true once this socket's first status came (Codex PR-2 r1 P2-3)
  const asked = new Map(); // request id -> the mode it asked
  // {mode, epoch, pid}: this page's switch whose console was reported late and still runs -- that run only (an
  // automatic restart is another; Codex PR-2 r3 P2-1), kept across a reopened socket (r3 P2-2)
  let lateStart = null;

  const entered = (mode) => {
    const epoch = st.epoch;
    onEntered(mode, () => live && st.epoch === epoch);
  };

  function draw() {
    const v = hubView(st, { clientId, live });
    if (!v) return;
    $("hub-bar").hidden = false;
    const seg = $("hub-modes");
    seg.replaceChildren(...v.buttons.map((b) => {
      const el = document.createElement("button");
      el.type = "button";
      el.textContent = b.label;
      el.setAttribute("aria-pressed", String(b.pressed));
      el.disabled = b.disabled;
      el.title = b.title;
      el.addEventListener("click", () => send("mode", b.mode));
      return el;
    }));
    $("hub-line").textContent = v.line;
    $("hub-hint").textContent = v.hint;
    $("hub-why").hidden = !v.why;
    if (v.why) {
      $("hub-why").dataset.tone = v.why.tone;
      $("hub-why-text").textContent = v.why.text;
    }
    const act = $("hub-action");
    act.hidden = !v.action;
    if (v.action) {
      act.textContent = v.action.label;
      act.disabled = v.action.disabled;
      act.onclick = () => (v.action.kind === "flash_retry" ? openFirmware()
        : send(v.action.kind, v.action.to ?? null, v.action.teleop ? { teleop: v.action.teleop } : {}));
    }
    const act2 = $("hub-action2");
    act2.hidden = !v.action2;
    if (v.action2) {
      act2.textContent = v.action2.label;
      act2.disabled = v.action2.disabled;
      act2.onclick = () => send(v.action2.kind, null);
    }
    const fwBtn = $("hub-fw-open");
    fwBtn.hidden = !(st.flash);
    fwBtn.disabled = v.firmware.disabled;
    fwBtn.title = v.firmware.title;
    if (firmware) drawFirmware();
    drawSurvey();
  }

  // survey -> map -> drive (PR-E): [조사 모드] with its name, [이동 모드], and the build's card
  function drawSurvey() {
    const f = surveyFlow(st, { clientId, live });
    $("hub-survey").hidden = !f;
    $("hub-build").hidden = !f?.build;
    if (!f) return;
    $("hub-survey-site").textContent = f.site;
    const name = $("hub-survey-name").value.trim();
    const go = $("hub-survey-go");
    go.disabled = f.survey.disabled || !f.nameOk(name);
    go.title = f.survey.title || (f.nameOk(name) ? "" : "조사 이름: 영문·숫자로 시작하는 48 자 이하");
    $("hub-drive-go").disabled = f.drive.disabled;
    $("hub-drive-go").title = f.drive.title;
    if (!f.build) return;
    $("hub-build").dataset.tone = f.build.tone;
    $("hub-build-line").textContent = f.build.line;
    $("hub-build-warn").hidden = f.build.warnings.length === 0;
    $("hub-build-warn").textContent = f.build.warnings.length ? `경고: ${f.build.warnings.join(" · ")}` : "";
    const drive = $("hub-build-drive");
    drive.hidden = !f.build.go;
    if (f.build.go) {
      drive.textContent = f.build.go.label;
      drive.disabled = f.build.go.disabled;
    }
    const again = $("hub-build-again");
    again.hidden = !f.build.again;
    if (f.build.again) {
      again.textContent = f.build.again.label;
      again.disabled = f.build.again.disabled;
      again.title = f.build.again.title;
    }
  }

  // the 펌웨어 control: the image list from GET /hub/firmware, read again on every open (plan 7.4)
  let firmware = null;
  // the job and request kind the list was opened for: another job, none, or the same job turning from a retry into a
  // finished one closes it (Codex 3a-2 r1 P2, r2 P2)
  let firmwareFor = null;
  const firmwareKey = () => `${st.flash?.job?.job_id ?? ""}:${firmwareChoices({ t: "hub_firmware", configured: true }, st)?.kind}`;
  let firmwareSeq = 0;
  async function openFirmware() {
    const seq = ++firmwareSeq; // a later open (or close) wins over a list still on its way (Codex 3a-2 r3 P2)
    const key = firmwareKey();
    firmwareFor = key;
    $("hub-fw-image").replaceChildren(); // a fresh open starts from the preferred image, not the last pick
    let fw = null;
    try {
      const r = await fetch("/hub/firmware", { cache: "no-store" });
      if (r.ok) fw = await r.json();
    } catch {
      fw = null;
    }
    if (seq !== firmwareSeq || key !== firmwareKey()) return;
    firmware = fw;
    if (!fw) $("hub-msg").textContent = "펌웨어 목록을 읽지 못함";
    drawFirmware();
  }

  function drawFirmware() {
    if (firmware && firmwareKey() !== firmwareFor) firmware = null;
    const c = firmwareChoices(firmware, st);
    $("hub-fw").hidden = !c;
    if (!c) return;
    const sel = $("hub-fw-image");
    const keep = sel.value;
    sel.replaceChildren(...c.images.map((i) => {
      const o = document.createElement("option");
      o.value = i.label;
      o.textContent = i.text;
      o.disabled = i.disabled;
      return o;
    }));
    const firstOk = c.images.find((i) => !i.disabled);
    const ok = (label) => c.images.some((i) => i.label === label && !i.disabled);
    if (ok(keep)) sel.value = keep;
    else if (ok(c.preferred)) sel.value = c.preferred; // a retry starts on the job's own image
    else if (firstOk) sel.value = firstOk.label;
    $("hub-fw-why").textContent = c.why ?? "";
    const go = $("hub-fw-go");
    go.disabled = Boolean(c.why) || !live;
    go.onclick = () => {
      const img = c.images.find((i) => i.label === sel.value && !i.disabled);
      if (!img) return;
      send(c.kind, null, { label: img.label, sha256: img.sha256, jobId: c.jobId });
      firmware = null;
      $("hub-fw").hidden = true;
    };
  }

  function send(kind, to, extra = {}) {
    if (!live || !ws || ws.readyState !== WebSocket.OPEN) {
      $("hub-msg").textContent = "허브 연결 없음 · 다시 연결 중";
      return;
    }
    seq += 1;
    const requestId = `${clientId}-${seq}`;
    asked.set(requestId, kind === "mode" ? to : kind === "revert" ? st.previous_mode : kind === "drive_map" ? "teleop" : null);
    $("hub-msg").textContent = "";
    const jobId = extra.jobId ?? st.flash?.job?.job_id ?? null;
    ws.send(JSON.stringify(hubRequest(kind, st, { to, clientId, leaseId: leaseId(), requestId, ...extra, jobId })));
  }

  function open() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    ws = new WebSocket(`${proto}//${location.host}/hub/api`);
    ws.onmessage = (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch {
        return;
      }
      if (msg.t === "hub_status") {
        st = msg;
        live = true;
        if (lateStart && (st.epoch !== lateStart.epoch || st.child?.pid !== lateStart.pid)) lateStart = null;
        else if (lateStart && st.child?.listening && st.child.mode === lateStart.mode) {
          const { mode } = lateStart;
          lateStart = null;
          entered(mode);
        }
        draw();
      } else if (msg.t === "hub_reply") {
        const mode = asked.get(msg.request_id);
        asked.delete(msg.request_id);
        const text = hubReplyText(msg);
        $("hub-msg").textContent = text ?? "";
        if (text) log(`모드 요청 · ${text}`, "warn");
        if (msg.ok && mode) entered(mode);
        else if (!msg.ok && msg.why === "start" && mode && st.child && st.child.mode === mode) {
          lateStart = { mode, epoch: st.epoch, pid: st.child.pid };
        }
      }
    };
    ws.onclose = () => {
      ws = null;
      live = false;
      asked.clear();
      draw();
      setTimeout(open, RETRY_MS);
    };
  }

  $("hub-fw-open").addEventListener("click", () => (firmware ? ((firmware = null), (firmwareSeq += 1), drawFirmware())
                                                              : openFirmware()));
  $("hub-survey-name").addEventListener("input", drawSurvey);
  $("hub-survey-go").addEventListener("click", () => {
    send("mode", "teleop", { teleop: surveyVariant($("hub-survey-name").value, $("hub-survey-explore").checked) });
  });
  $("hub-drive-go").addEventListener("click", () => send("mode", "teleop", { teleop: { kind: "drive" } }));
  $("hub-build-drive").addEventListener("click", () => {
    const go = surveyFlow(st, { clientId, live })?.build?.go;
    if (go && !go.disabled) send("drive_map", null, { build: go.build });
  });
  $("hub-build-again").addEventListener("click", () => {
    const again = surveyFlow(st, { clientId, live })?.build?.again;
    if (again && !again.disabled) send("survey_build", null, { folder: again.folder });
  });
  draw();
  open();
  // the survey card's [지도 만들기] goes to the hub (main.js): send(kind, to, extra)
  return { get status() { return st; }, send };
}
