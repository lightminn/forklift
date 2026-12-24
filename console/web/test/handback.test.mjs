// Hand driving after a short silence (lead 2026-12-24): what the page that drove asks for, and when it does not.
import { test } from "node:test";
import assert from "node:assert/strict";
import { BACK_TEXT, createHandBack } from "../js/handback.js";

const state = (more = {}) => ({ mode: "PAUSED", armed: false, stopped_confirmed: true, stop_latch: null, teleop_allowed: true,
  lease: { holder: null }, hand_back: { id: 1, client_id: "me", how: "auto", why: "lease_expired" }, ...more });
const mine = { lease: { holder: "me" } };
const on = { hasLease: true, live: true };

test("the lease, TELEOP and the arming, one after the other, with nothing pressed", () => {
  const h = createHandBack({ clientId: "me" });
  assert.equal(h.next(state(), { hasLease: false, live: true }), "lease");
  assert.equal(h.next(state({ ...mine, stopped_confirmed: false }), on), null); // still rolling
  assert.equal(h.next(state(mine), on), "teleop");
  assert.equal(h.next(state({ ...mine, mode: "TELEOP", stop_latch: "lease_expired" }), on), null);
  assert.equal(h.next(state({ ...mine, mode: "TELEOP" }), on), "arm");
  assert.equal(h.next(state({ ...mine, mode: "TELEOP", armed: true }), on), null);
  assert.equal(h.line(state()).text, BACK_TEXT);
});

test("half a second: the lease is still held, only the arming is asked", () => {
  const h = createHandBack({ clientId: "me" });
  const st = state({ ...mine, mode: "TELEOP", hand_back: { id: 1, client_id: "me", how: "auto", why: "expired" } });
  assert.equal(h.next(st, on), "arm");
});

test("not another page's drive, not one taken meanwhile, not on a page nobody looks at", () => {
  assert.equal(createHandBack({ clientId: "other" }).next(state(), { hasLease: false, live: true }), null);
  assert.equal(createHandBack({ clientId: "other" }).line(state()), null);
  const h = createHandBack({ clientId: "me" });
  assert.equal(h.next(state({ lease: { holder: "other" } }), { hasLease: false, live: true }), null);
  assert.equal(h.next(state(), { hasLease: false, live: false }), null);
  assert.equal(h.next(state({ hand_back: null }), on), null);
});

test("over ten seconds: nothing until [이어 가기], then the same way through", () => {
  const h = createHandBack({ clientId: "me" });
  const late = { hand_back: { id: 4, client_id: "me", how: "press", why: "lease_expired" } };
  assert.equal(h.next(state(late), { hasLease: false, live: true }), null);
  assert.deepEqual(h.line(state(late)), { text: null, button: true });
  h.press(state(late));
  assert.deepEqual(h.line(state(late)), { text: BACK_TEXT, button: false });
  assert.equal(h.next(state(late), { hasLease: false, live: true }), "lease");
  assert.equal(h.next(state({ ...late, ...mine, mode: "TELEOP" }), on), "arm");
  const next = { hand_back: { id: 5, client_id: "me", how: "press", why: "lease_expired" } };
  assert.equal(h.next(state(next), { hasLease: false, live: true }), null); // the press was for that one
});

test("the operator's own stop or letting go outlives the states that waited in the tunnel", () => {
  const h = createHandBack({ clientId: "me" });
  h.letGo();
  assert.equal(h.step(state({ ...mine, mode: "TELEOP", armed: true, hand_back: null }), 0, on, () => assert.fail()), null);
  assert.equal(h.next(state(), { hasLease: false, live: true }), null);
  assert.equal(h.line(state()), null);
  h.byHand();
  assert.equal(h.next(state(), { hasLease: false, live: true }), "lease");
});

test("letting go is kept over a reload of the tab, another tab's is not", () => {
  const kept = new Map();
  const store = { getItem: (k) => kept.get(k) ?? null, setItem: (k, v) => kept.set(k, v), removeItem: (k) => kept.delete(k) };
  createHandBack({ clientId: "me", store }).letGo();
  assert.equal(createHandBack({ clientId: "me", store }).next(state(), { hasLease: false, live: true }), null);
  const copy = { ...state(), hand_back: { ...state().hand_back, client_id: "copy" } };
  assert.equal(createHandBack({ clientId: "copy", store }).next(copy, { hasLease: false, live: true }), "lease");
  createHandBack({ clientId: "me", store }).byHand();
  assert.equal(createHandBack({ clientId: "me", store }).next(state(), { hasLease: false, live: true }), "lease");
});

test("a drive by video goes on with the picture", () => {
  const h = createHandBack({ clientId: "me" });
  const st = state({ ...mine, mode: "TELEOP" });
  assert.equal(h.next(st, { ...on, picture: false }), null);
  assert.equal(h.next(st, { ...on, picture: true }), "arm");
});

test("one ask at a time, a refused one again later, and a new connection forgets the old answer", async () => {
  const h = createHandBack({ clientId: "me" });
  const sent = [];
  let answer;
  const send = (what) => { sent.push(what); return new Promise((r) => { answer = r; }); };
  const st = state({ ...mine, mode: "TELEOP" });
  h.step(st, 1000, on, send);
  h.step(st, 2000, on, send);
  assert.deepEqual(sent, ["arm"]);
  answer({ t: "reject" });
  await new Promise((r) => setTimeout(r, 0));
  h.step(st, 1200, on, send); // too soon after the first
  assert.equal(sent.length, 1);
  h.step(st, 2100, on, send);
  assert.equal(sent.length, 2);
  h.reconnected();
  h.step(st, 3000, on, send);
  assert.equal(sent.length, 3);
});
