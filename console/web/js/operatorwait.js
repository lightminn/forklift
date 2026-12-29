// The truck waits for its lost operator (docs/plans/2026-12-17-operator-loss-pause.md): armed and standing for at most
// five minutes, until the same page is heard again (protocol.js asks for the control) or asks to go on. Kept for a person
// (left_s null) it goes on by the press alone. What the strip on top says, and that press: it takes the control back first
// when this page has not got it yet.
import { missionActive, onForks } from "./placement.js";

export const LOST = "real:operator_lost";
const IN_PALLET = ["insert", "withdraw"];
const ASK_MS = 500;
// kept for a person, without a limit: it did not pass by itself in time
const KEPT = { loop_slow: "컴퓨터가 느려 차가 서 있습니다", computer_too_slow: "컴퓨터가 자꾸 느려져 차가 서 있습니다",
  layer_latency_exceeded: "장애물 지도가 늦어 차가 서 있습니다", "layer:missing": "장애물 지도가 늦어 차가 서 있습니다",
  moved_in_silence: "보드와 연결이 끊긴 동안 차가 움직여 서 있습니다",
  wheels_stand: "두 바퀴가 돌지 않아 차가 서 있습니다 · 바퀴나 포크에 걸린 것을 치워 주세요" };
// the connection, the control or its generation moved on under the request: asked again on the new one
const MOVED = new Set(["stale_wait", "stale", "no_lease", "stale_lease", "stale_control", "stale_epoch"]);

// null: nothing to show. ``ageS``: how old the status is (the seconds run on between two of them).
export function waitView(status, { clientId = null, ageS = 0 } = {}) {
  const w = status?.operator_wait;
  if (w) {
    const kept = w.left_s === null;
    const left = kept ? null : Math.max(0, Math.ceil(w.left_s - ageS));
    const load = w.loaded ? "팔레트를 들고 있습니다 · " : "";
    if (w.resume) {
      return { kind: "going", title: "곧 이어 갑니다", left, goOn: false,
        text: `${load}차가 완전히 섰는지와 지금 위치를 확인하고 있습니다${w.loaded ? " · 내려간 포크는 먼저 올린 뒤 움직입니다" : ""}` };
    }
    const other = status.lease?.holder && status.lease.holder !== clientId;
    if (!kept) {
      const mine = w.mine ?? (clientId === null || !w.client_id || w.client_id === clientId);
      return { kind: "wait", title: "조종 화면의 신호가 끊겨 차가 서 있습니다", left, goOn: mine && !other && !w.look, // at its look no mission waits for a press
        text: load + (mine ? "신호가 돌아오면 하던 작업을 스스로 이어 갑니다 · 5분이 지나면 작업을 끝냅니다"
          : "조종하던 화면의 신호가 돌아오면 스스로 이어 갑니다 · 다른 화면이 조종권을 받으면 작업을 끝냅니다") };
    }
    return { kind: "wait", title: KEPT[w.reason] ?? "차가 서서 기다리고 있습니다", left, goOn: !other,
      text: load + (other ? "다른 화면이 조종하고 있습니다 · 그 화면에서 이어 갈 수 있습니다" : "작업은 그대로 있습니다 · 이어가기를 누르면 하던 작업을 계속합니다") };
  }
  const m = status?.mission;
  if (m?.end_reason !== LOST || missionActive(status) || !(status.mode === "STOPPED" || status.permit?.state === "LATCHED")) return null;
  const loaded = onForks(status, true);
  const load = loaded ? "팔레트를 들고 있습니다 · " : IN_PALLET.includes(m.phase) ? "포크가 팔레트에 들어가 있을 수 있습니다 · " : "";
  return { kind: "ended", title: "기다리는 시간이 지나 작업을 끝냈습니다", left: null, goOn: false,
    text: `조종 화면의 신호가 5분 동안 돌아오지 않았거나 다른 화면이 조종권을 받았습니다 · ${load}${Number.isInteger(status.field_recovery)
      ? "현장에서 팔레트를 정리한 뒤 현장 복구 완료를 누르세요" : "주변을 확인하고 정지를 풀어 주세요"}` };
}

// One press, good for as long as the truck waits: through a connection that breaks again, a late answer or a late
// status. Only for that wait: another one of the same mission, after the truck went on, needs its own press. Resolves with what to tell the operator ("" when it was taken, or the wait is over).
export async function goOn(session, { askLease, rejectText, wanted = () => true, sleep = (ms) => new Promise((r) => { setTimeout(r, ms); }), now = () => performance.now() }) {
  const id = session.realStatus?.mission?.mission_id;
  const wait = session.realStatus?.operator_wait?.id; // the same through every loss, until the truck goes on
  const w = session.realStatus?.operator_wait;
  const until = !w ? 0 : w.left_s === null ? Infinity : session.realStatusAt + 1000 * w.left_s;
  const left = () => until - now();
  const waiting = () => wanted() && left() > 0 && Boolean(session.realStatus?.operator_wait) && session.realStatus.mission?.mission_id === id
    && session.realStatus.operator_wait.id === wait;
  while (waiting()) {
    if (!session.hasLease) {
      // a reloaded or reconnected page is already asking: its answer is the one to use, a second ask is refused
      if (!session.leaseAsk) askLease();
      const r = await Promise.race([session.leaseAsk, sleep(ASK_MS)]);
      if (r?.reason === "lease_reserved") return "조종 권한을 받지 못했습니다 · 처음 조종하던 화면에서 누르세요";
    } else if (session.realStatusLease === session.generations.lease_id) { // a status of this very control: its generation
      const seen = session.realStatus;
      if (seen.operator_wait.resume) return "";
      const r = await Promise.race([session.request("mission_resume", { mission_id: id, wait_id: wait }), sleep(Math.min(left(), 10000))]);
      if (r?.t === "ack") return "";
      if (r && !MOVED.has(r.reason)) return waiting() ? `받아들여지지 않았습니다 · ${rejectText(r.reason)} · 다시 누르세요` : "";
      while (waiting() && session.hasLease && session.realStatus === seen) await sleep(50);
      continue;
    }
    await sleep(50);
  }
  return "";
}

export function bindOperatorWait(m, { clientId, askLease, rejectText, pressStop, $ = (id) => document.getElementById(id) }) {
  let pending = false;
  let note = "";
  let stopped = false;
  $("op-wait-go").onclick = async () => {
    if (pending) return;
    pending = true;
    note = "";
    stopped = false;
    try {
      note = await goOn(m.session, { askLease, rejectText, wanted: () => !stopped });
    } finally {
      pending = false;
    }
  };
  // at the finger's touch: the strip can go away before it lifts, and then no click comes
  const stop = () => pressStop("console");
  $("op-wait-stop").onpointerdown = stop;
  $("op-wait-stop").onclick = (ev) => { if (ev.detail === 0) stop(); }; // the keyboard's
  return {
    cancel() { stopped = true; }, // any STOP of this page takes the press before it back
    render() {
      const v = waitView(m.session.realStatus, { clientId, ageS: (performance.now() - (m.session.realStatusAt ?? performance.now())) / 1000 });
      const box = $("op-wait");
      box.hidden = v === null;
      if (v === null) { note = ""; return; }
      const set = (id, text) => { if ($(id).textContent !== text) $(id).textContent = text; };
      box.dataset.kind = v.kind;
      set("op-wait-left", v.left === null ? "" : `${v.left}초`);
      set("op-wait-title", v.title);
      set("op-wait-text", v.kind === "wait" && note ? note : v.text);
      $("op-wait-go").hidden = !v.goOn;
      $("op-wait-go").disabled = pending;
      $("op-wait-stop").hidden = v.kind === "ended";
    },
  };
}
