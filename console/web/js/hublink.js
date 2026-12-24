// The console hub beside the page: its status, pushed on /hub/api, and the requests (contract: js/hub.js, tools/
// console_hub.py). No DOM. Null status while the page is served without a hub.

import { hubRequest } from "./hub.js";

const RETRY_MS = 2000;

export function createHubLink({ clientId, leaseId, onStatus = () => {} }) {
  let status = null;
  let live = false; // this socket's first status came
  let ws = null;
  let seq = 0;
  const waiting = new Map(); // request id -> resolve

  function open() {
    ws = new WebSocket(`${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/hub/api`);
    ws.onmessage = (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch {
        return;
      }
      if (msg.t === "hub_status") {
        status = msg;
        live = true;
        onStatus(msg);
      } else if (msg.t === "hub_reply") {
        waiting.get(msg.request_id)?.(msg);
        waiting.delete(msg.request_id);
      }
    };
    ws.onclose = () => {
      live = false;
      for (const done of waiting.values()) done({ ok: false, why: "closed" });
      waiting.clear();
      setTimeout(open, RETRY_MS);
    };
  }

  async function start() {
    try {
      const res = await fetch("/hub/status", { cache: "no-store" });
      const first = res.ok ? await res.json() : null;
      if (first?.t !== "hub_status") return;
      status = first;
      onStatus(first);
      open();
    } catch {
      setTimeout(start, RETRY_MS); // the hub is not up yet, or the truck out of reach
    }
  }
  start();

  return {
    get status() { return status; },
    get live() { return live; },
    // a request of the hub; resolves to its reply {ok, why}
    send(kind, fields = {}) {
      if (!live) return Promise.resolve({ ok: false, why: "closed" });
      seq += 1;
      const requestId = `${clientId}-${seq}`;
      return new Promise((resolve) => {
        waiting.set(requestId, resolve);
        ws.send(JSON.stringify(hubRequest(kind, status, { clientId, leaseId: leaseId(), requestId, ...fields })));
      });
    },
  };
}
