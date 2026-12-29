// The strip for a lost operator (docs/plans/2026-12-17-operator-loss-pause.md): what it says, and the one press.
import { test } from "node:test";
import assert from "node:assert/strict";
import { createSession } from "../js/protocol.js";
import { bindOperatorWait, goOn, waitView } from "../js/operatorwait.js";
import { nextStep } from "../js/placement.js";

const WAIT = { id: 41, left_s: 7.2, reason: "disconnected", losses: 1, resume: false, phase: "transport", loaded: true };
const status = (more = {}) => ({ t: "real_status", session_epoch: 3, control_gen: 8, lease: { holder: null }, mode: "AUTO",
  mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null }, permit: { state: "ARMED" }, operator_wait: WAIT, ...more });

test("the seconds run on between two statuses, and the pallet on the forks is named", () => {
  const v = waitView(status(), { clientId: "a", ageS: 1.5 });
  assert.equal(v.kind, "wait");
  assert.equal(v.left, 6);
  assert.equal(v.goOn, true);
  assert.match(v.text, /팔레트를 들고 있습니다/);
  assert.equal(waitView(status(), { ageS: 60 }).left, 0);
  assert.equal(waitView(status({ operator_wait: null })), null);
  assert.equal(waitView(null), null);
});

test("kept for a person: why it stands, no seconds, the button; one press goes through", async () => {
  const kept = { ...WAIT, left_s: null, reason: "layer_latency_exceeded", loaded: false };
  const v = waitView(status({ operator_wait: kept, lease: { holder: "a" } }), { clientId: "a", ageS: 90 });
  assert.equal(v.left, null);
  assert.equal(v.goOn, true);
  assert.match(v.title, /지도가 늦어/);
  assert.match(v.text, /작업은 그대로/);
  const asked = [];
  const s = { realStatus: status({ operator_wait: kept, lease: { holder: "a" } }), realStatusAt: 0, realStatusLease: 5, generations: { lease_id: 5 }, hasLease: true,
    request: async (t, m) => { asked.push([t, m.mission_id]); return { t: "ack" }; } };
  assert.equal(await goOn(s, { askLease: () => {}, rejectText: (r) => r, now: () => 9e6 }), "");
  assert.deepEqual(asked, [["mission_resume", "M1"]]);
});

test("another page in control: no button that cannot work here", () => {
  assert.equal(waitView(status({ lease: { holder: "b" } }), { clientId: "a" }).goOn, false);
  assert.equal(waitView(status({ lease: { holder: "a" } }), { clientId: "a" }).goOn, true);
});

test("a lost operator: this page says it goes on by itself, another one offers no press that would end the job", () => {
  const w = { ...WAIT, left_s: 280, client_id: "a" };
  assert.match(waitView(status({ operator_wait: w }), { clientId: "a" }).text, /스스로 이어 갑니다/);
  assert.equal(waitView(status({ operator_wait: w }), { clientId: "a" }).goOn, true);
  assert.equal(waitView(status({ operator_wait: w }), { clientId: "b" }).goOn, false);
  assert.equal(waitView(status({ operator_wait: { ...w, look: true } }), { clientId: "a" }).goOn, false); // at its look no mission to go on with
  assert.match(waitView(status({ operator_wait: w }), { clientId: "b" }).text, /작업을 끝냅니다/);
});

test("the control ran out on a slow link with the connection open: this page asks for it again, another one does not", async () => {
  const ask = async (clientId, more = {}) => {
    let t = 0;
    const sent = [];
    const s = createSession({ clientId, send: (m) => sent.push(m), now: () => t, newId: () => `r${sent.length}` });
    s.onMessage({ t: "welcome", session_epoch: 3 });
    for (t = 0; t < 2500; t += 100) {
      s.onMessage(status({ operator_wait: { ...WAIT, left_s: 280, client_id: "a", ...more } }));
      const last = sent.at(-1);
      if (last && t % 1000 === 500) s.onMessage({ t: "reject", request_id: last.request_id, reason: "lease_reserved" });
      await null; // the answer reaches who asked
      await null;
    }
    return sent.filter((m) => m.t === "lease_request").length;
  };
  assert.equal(await ask("a"), 3); // one at a time, a second apart
  assert.equal(await ask("b"), 0);
  assert.equal(await ask("a", { left_s: null }), 0); // kept for a person: the press asks
});

test("a STOP pressed while nothing went through is said before the control is asked back", () => {
  const sent = [];
  const s = createSession({ clientId: "a", send: (m) => sent.push(m), now: () => 0, newId: () => `r${sent.length}` });
  s.onMessage({ t: "welcome", session_epoch: 3 });
  s.request("lease_request");
  s.onMessage({ t: "ack", request_id: sent.at(-1).request_id, lease_id: "L" });
  s.onDisconnect();
  s.stop("console");
  sent.length = 0;
  s.onMessage({ t: "welcome", session_epoch: 3 });
  assert.deepEqual(sent.map((m) => [m.t, m.back]), [["stop", undefined], ["lease_request", true]]);
});

test("pressed already: it says what it waits for", () => {
  const v = waitView(status({ operator_wait: { ...WAIT, resume: true } }), { clientId: "a" });
  assert.equal(v.kind, "going");
  assert.equal(v.goOn, false);
});

test("the time ran out: why, what is on the forks, what is next; gone once it is rearmed", () => {
  const ended = { operator_wait: null, mode: "STOPPED", permit: { state: "LATCHED", reason: "operator_lost" } };
  const mission = { status: "failed", mission_id: "M1", phase: "transport", end_reason: "real:operator_lost" };
  const v = waitView(status({ ...ended, mission }));
  assert.equal(v.kind, "ended");
  assert.match(v.text, /팔레트를 들고 있습니다 · 주변을 확인하고 정지를 풀어/);
  assert.match(waitView(status({ ...ended, mission, field_recovery: 2 })).text, /현장 복구 완료/);
  assert.doesNotMatch(waitView(status({ ...ended, mission: { ...mission, phase: "approach" } })).text, /팔레트/);
  assert.match(waitView(status({ ...ended, mission: { ...mission, phase: "insert" } })).text, /들어가 있을 수/);
  assert.equal(waitView(status({ operator_wait: null, mode: "PAUSED", permit: { state: "OFF" }, mission })), null);
  assert.equal(waitView(status({ ...ended, mission: { ...mission, end_reason: "stop" } })), null);
});

test("the work card does not say it drives while it waits", () => {
  const s = status({ placement: { rev: 1, pallet: null, drop: null, kinds: [], supports: [] } });
  assert.equal(nextStep({ status: s, targets: null, mine: true }).key, "operator_wait");
});

// a clock that moves to the next timer only once nothing else is left to run
function clock() {
  const timers = [];
  let t = 0;
  const run = async (done) => {
    let over = false;
    const out = done.finally(() => { over = true; });
    while (!over) {
      await new Promise((f) => { setImmediate(f); });
      if (over || !timers.length) continue;
      timers.sort((a, b) => a.at - b.at);
      const next = timers.shift();
      t = Math.max(t, next.at);
      next.f();
    }
    return out;
  };
  return { now: () => t, sleep: (ms) => new Promise((f) => { timers.push({ at: t + ms, f }); }), run };
}

// a page and a vehicle that answers as told: ``answers`` maps a request kind to its replies in order
function rig(answers, { lease = null } = {}) {
  const sent = [];
  let n = 0;
  const c = clock();
  const s = createSession({ clientId: "a", now: c.now, newId: () => `r${++n}`, send: (m) => {
    sent.push(m);
    const a = answers[m.t]?.shift();
    if (a) queueMicrotask(() => { s.onMessage({ request_id: m.request_id, ...a }); a.after?.(); });
  } });
  s.onMessage({ t: "welcome", api: "console/1", session_epoch: 3, capabilities: {} });
  if (lease) s.onMessage({ t: "ack", lease_id: lease });
  s.onMessage(status({ lease: { holder: lease ? "a" : null } }));
  const go = (askLease = () => s.request("lease_request")) => c.run(goOn(s, { askLease, rejectText: (r) => r, sleep: c.sleep, now: c.now }));
  return { s, sent, go, at: (ms, f) => c.sleep(ms).then(f) };
}
const held = (more = {}) => status({ control_gen: 9, lease: { holder: "a" }, ...more });

test("in control: one request, with the mission's name", async () => {
  const r = rig({ mission_resume: [{ t: "ack" }] }, { lease: "L1" });
  assert.equal(await r.go(), "");
  assert.deepEqual(r.sent.map((m) => [m.t, m.mission_id, m.lease_id, m.control_gen]), [["mission_resume", "M1", "L1", 8]]);
});

test("not in control: the control first, then on with the new generation, at one press", async () => {
  const r = rig({ lease_request: [{ t: "ack", lease_id: "L2", after: () => r.s.onMessage(held()) }], mission_resume: [{ t: "ack" }] });
  assert.equal(await r.go(), "");
  assert.deepEqual(r.sent.map((m) => [m.t, m.lease_id, m.control_gen]), [["lease_request", undefined, 8], ["mission_resume", "L2", 9]]);
});

test("a reloaded page already asks for the control: no second ask", async () => {
  const r = rig({ mission_resume: [{ t: "ack" }] });
  r.s.request("lease_request");
  const done = r.go();
  r.s.onMessage({ t: "ack", request_id: r.sent[0].request_id, lease_id: "L3" });
  r.s.onMessage(held());
  assert.equal(await done, "");
  assert.deepEqual(r.sent.map((m) => m.t), ["lease_request", "mission_resume"]);
  assert.equal(r.s.leaseAsk, null);
});

test("the generation moved on under the request: asked once more on the new one", async () => {
  const r = rig({ mission_resume: [{ t: "reject", reason: "stale_control", after: () => r.s.onMessage(held({ control_gen: 10 })) }, { t: "ack" }] }, { lease: "L1" });
  assert.equal(await r.go(), "");
  assert.deepEqual(r.sent.map((m) => m.control_gen), [8, 10]);
});

test("refused: it says so, and the wait's own end says nothing", async () => {
  const r = rig({ lease_request: [{ t: "reject", reason: "lease_reserved" }, { t: "reject", reason: "lease_reserved" }] });
  assert.match(await r.go(), /조종 권한을 받지 못했습니다/);
  const q = rig({ mission_resume: [{ t: "reject", reason: "invalid", after: () => q.s.onMessage(held({ operator_wait: null })) }] }, { lease: "L1" });
  assert.equal(await q.go(), "");
});

test("pressed while the connection is down: on as soon as it is back, however often the ask was dropped", async () => {
  const r = rig({ mission_resume: [{ t: "ack" }] }, { lease: "L1" });
  r.s.onDisconnect();
  let n = 0;
  const askLease = () => { const id = `x${++n}`; r.s.request("lease_request", {}, { requestId: id }); r.at(1500, () => r.s.forget(id)); };
  r.at(4000, () => {
    r.s.onMessage({ t: "welcome", api: "console/1", session_epoch: 3, capabilities: {} }); // the page asks again by itself
    r.at(300, () => { r.s.onMessage({ t: "ack", request_id: r.sent.at(-1).request_id, lease_id: "L4" }); r.s.onMessage(held({ operator_wait: { ...WAIT, left_s: 2.9 } })); });
  });
  const done = r.go(askLease);
  assert.equal(await done, "");
  const on = r.sent.filter((m) => m.t === "mission_resume");
  assert.deepEqual(on.map((m) => [m.lease_id, m.control_gen]), [["L4", 9]]);
});

test("the request was lost with its connection: the old one is refused, a new one goes on", async () => {
  const r = rig({ mission_resume: [{ t: "reject", reason: "stale", after: () => r.s.onMessage(held({ control_gen: 12 })) }, { t: "ack" }] }, { lease: "L1" });
  assert.equal(await r.go(), "");
  assert.deepEqual(r.sent.map((m) => m.control_gen), [8, 12]);
});

test("the wait's time is the press's: nothing is sent after it", async () => {
  const r = rig({}, { lease: "L1" });
  r.s.onDisconnect();
  assert.equal(await r.go(), "");
  assert.equal(r.sent.filter((m) => m.t === "mission_resume").length, 0);
});

test("[정지] goes out at the touch, and takes the press before it back", async () => {
  const els = {};
  const $ = (id) => (els[id] ??= { dataset: {}, textContent: "" });
  const stops = [];
  const r = rig({ lease_request: [] });
  const w = bindOperatorWait({ session: r.s }, { clientId: "a", askLease: () => r.s.request("lease_request"), rejectText: (x) => x, pressStop: (x) => { w.cancel(); stops.push(x); }, $ });
  const done = els["op-wait-go"].onclick();
  els["op-wait-stop"].onpointerdown();
  els["op-wait-stop"].onclick({ detail: 1 });
  assert.deepEqual(stops, ["console"]);
  r.s.onMessage({ t: "ack", request_id: r.sent[0].request_id, lease_id: "L2" });
  r.s.onMessage(held());
  await done;
  assert.equal(r.sent.filter((m) => m.t === "mission_resume").length, 0);
});

test("the truck went on and waits again: the first press is not the second wait's", async () => {
  const r = rig({}, { lease: "L1" });
  r.at(2000, () => {
    r.s.onDisconnect();
    r.s.onMessage({ t: "welcome", api: "console/1", session_epoch: 3, capabilities: {} });
    r.s.onMessage({ t: "ack", request_id: r.sent.at(-1).request_id, lease_id: "L2" });
    r.s.onMessage(held({ control_gen: 11, operator_wait: { ...WAIT, id: 42, left_s: 5.6, losses: 1 } })); // began 0.4 s after the first one (Codex round 3)
    r.s.onMessage({ t: "reject", request_id: r.sent[0].request_id, reason: "stale" });
  });
  assert.equal(await r.go(), "");
  assert.equal(r.sent.filter((m) => m.t === "mission_resume").length, 1);
});

test("lost again in the same wait: the press still holds, however late the status came", async () => {
  const r = rig({ mission_resume: [null, { t: "ack" }] }, { lease: "L1" });
  r.at(2000, () => {
    r.s.onMessage(held({ control_gen: 11, operator_wait: { ...WAIT, left_s: 6.9, losses: 2 } }));
    r.s.onMessage({ t: "reject", request_id: r.sent[0].request_id, reason: "stale" });
  });
  assert.equal(await r.go(), "");
  assert.equal(r.sent.filter((m) => m.t === "mission_resume").length, 2);
});
