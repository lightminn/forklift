// The truck waits for its lost operator (docs/plans/2026-12-17-operator-loss-pause.md): armed and standing for at most
// ten seconds, until the same page asks to go on. What the strip on top says, and the one press that goes on: it takes
// the control back first when this page has not got it yet. Getting the control back moves nothing by itself.
import { missionActive, onForks } from "./placement.js";

export const LOST = "real:operator_lost";
const IN_PALLET = ["insert", "withdraw"];
const STATUS_MS = 3000;
const ROUNDS = 2;
// the control or its generation moved on between the last status and the request: asked once more on the new one
const MOVED = new Set(["no_lease", "stale_lease", "stale_control"]);

// null: nothing to show. ``ageS``: how old the status is (the seconds run on between two of them).
export function waitView(status, { clientId = null, ageS = 0 } = {}) {
  const w = status?.operator_wait;
  if (w) {
    const left = Math.max(0, Math.ceil(w.left_s - ageS));
    const load = w.loaded ? "팔레트를 들고 있습니다 · " : "";
    if (w.resume) {
      return { kind: "going", title: "곧 이어 갑니다", left, goOn: false,
        text: `${load}차가 완전히 섰는지와 지금 위치를 확인하고 있습니다${w.loaded ? " · 내려간 포크는 먼저 올린 뒤 움직입니다" : ""}` };
    }
    const other = status.lease?.holder && status.lease.holder !== clientId;
    return { kind: "wait", title: "화면 연결이 끊겨 차가 서 있습니다", left, goOn: !other,
      text: load + (other ? "다른 화면이 조종하고 있습니다 · 그 화면에서 이어 갈 수 있습니다" : "이어가기를 누르면 하던 작업을 계속합니다 · 시간이 지나면 작업을 끝냅니다") };
  }
  const m = status?.mission;
  if (m?.end_reason !== LOST || missionActive(status) || !(status.mode === "STOPPED" || status.permit?.state === "LATCHED")) return null;
  const loaded = onForks(status, true);
  const load = loaded ? "팔레트를 들고 있습니다 · " : IN_PALLET.includes(m.phase) ? "포크가 팔레트에 들어가 있을 수 있습니다 · " : "";
  return { kind: "ended", title: "기다리는 시간이 지나 작업을 끝냈습니다", left: null, goOn: false,
    text: `화면 연결이 끊긴 뒤 이어가기를 누르지 않았습니다 · ${load}${Number.isInteger(status.field_recovery)
      ? "현장에서 팔레트를 정리한 뒤 현장 복구 완료를 누르세요" : "주변을 확인하고 정지를 풀어 주세요"}` };
}

// One press. Resolves with what to tell the operator ("" when it was taken, or the wait is over).
export async function goOn(session, { askLease, rejectText, sleep = (ms) => new Promise((r) => { setTimeout(r, ms); }), now = () => performance.now() }) {
  const id = session.realStatus?.mission?.mission_id;
  const waiting = () => Boolean(session.realStatus?.operator_wait) && session.realStatus.mission?.mission_id === id;
  const current = () => session.hasLease && session.realStatusLease === session.generations.lease_id;
  let why = "";
  for (let round = 0; round < ROUNDS && waiting(); round += 1) {
    // a reloaded or reconnected page is already asking: its answer is the one to use, a second ask is refused
    for (let i = 0; i < 2 && !session.hasLease; i += 1) await (session.leaseAsk ? Promise.race([session.leaseAsk, sleep(STATUS_MS)]) : askLease());
    if (!session.hasLease) return waiting() ? "조종 권한을 받지 못했습니다 · 처음 조종하던 화면에서 다시 누르세요" : "";
    for (const t0 = now(); !current() && now() - t0 < STATUS_MS;) await sleep(50);
    if (!current()) return session.hasLease ? "차의 새 상태가 오지 않습니다 · 다시 누르세요" : "그사이 연결이 다시 끊겼습니다 · 다시 누르세요";
    if (!waiting() || session.realStatus.operator_wait.resume) return "";
    const seen = session.realStatus;
    const r = await session.request("mission_resume", { mission_id: id });
    if (r?.t === "ack") return "";
    why = r?.reason;
    if (!MOVED.has(why)) break;
    for (const t0 = now(); session.realStatus === seen && now() - t0 < STATUS_MS;) await sleep(50);
  }
  return waiting() ? `받아들여지지 않았습니다 · ${rejectText(why)} · 다시 누르세요` : "";
}

export function bindOperatorWait(m, { clientId, askLease, rejectText, pressStop, $ = (id) => document.getElementById(id) }) {
  let pending = false;
  let note = "";
  $("op-wait-go").onclick = async () => {
    if (pending) return;
    pending = true;
    note = "";
    try {
      note = await goOn(m.session, { askLease, rejectText });
    } finally {
      pending = false;
    }
  };
  $("op-wait-stop").onclick = () => pressStop("console");
  return {
    render() {
      const v = waitView(m.session.realStatus, { clientId, ageS: m.realAt === null || m.realAt === undefined ? 0 : (performance.now() - m.realAt) / 1000 });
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
