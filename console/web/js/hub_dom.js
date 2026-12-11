// The console hub's mode bar on the page (plan docs/plans/2026-12-10-console-hub.md, PR-2). Drawn only when
// GET /hub/status answers the hub's status, so a page without a hub (mock vehicle, Isaac live, gateway) is unchanged.
// The bar's state comes from /hub/api, which pushes the status on every change; a closed socket (the hub restarting)
// is opened again every 2 s.

import { handoverText, hubReplyText, hubRequest, hubView } from "./hub.js";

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
      act.onclick = () => send(v.action.kind, v.action.to ?? null);
    }
  }

  function send(kind, to) {
    if (!live || !ws || ws.readyState !== WebSocket.OPEN) {
      $("hub-msg").textContent = "허브 연결 없음 · 다시 연결 중";
      return;
    }
    seq += 1;
    const requestId = `${clientId}-${seq}`;
    asked.set(requestId, kind === "mode" ? to : st.previous_mode);
    $("hub-msg").textContent = "";
    ws.send(JSON.stringify(hubRequest(kind, st, { to, clientId, leaseId: leaseId(), requestId })));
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

  draw();
  open();
  return { get status() { return st; } };
}
