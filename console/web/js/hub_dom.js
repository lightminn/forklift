// The console hub's mode bar on the page (plan docs/plans/2026-12-10-console-hub.md, PR-2). Drawn only when
// GET /hub/status answers the hub's status, so a page without a hub (mock vehicle, Isaac live, gateway) is unchanged.
// The bar's state comes from /hub/api, which pushes the status on every change; a closed socket (the hub restarting)
// is opened again every 2 s.

import { hubReplyText, hubRequest, hubView } from "./hub.js";

const $ = (id) => document.getElementById(id);
const RETRY_MS = 2000;

export async function startHub({ clientId, leaseId, log = () => {} }) {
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

  function draw() {
    const v = hubView(st, { clientId });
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
    if (!ws || ws.readyState !== WebSocket.OPEN) {
      $("hub-msg").textContent = "허브 연결 없음 · 다시 연결 중";
      return;
    }
    seq += 1;
    $("hub-msg").textContent = "";
    ws.send(JSON.stringify(hubRequest(kind, st, { to, clientId, leaseId: leaseId(), requestId: `${clientId}-${seq}` })));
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
        draw();
      } else if (msg.t === "hub_reply") {
        const text = hubReplyText(msg);
        $("hub-msg").textContent = text ?? "";
        if (text) log(`모드 요청 · ${text}`, "warn");
      }
    };
    ws.onclose = () => {
      ws = null;
      setTimeout(open, RETRY_MS);
    };
  }

  draw();
  open();
  return { get status() { return st; } };
}
