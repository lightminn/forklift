import { test } from "node:test";
import assert from "node:assert/strict";
import { bindHold } from "../js/hold.js";

function fakeEl() {
  const handlers = {};
  return {
    disabled: false,
    captured: new Set(),
    getAttribute: () => null,
    addEventListener(t, f) { (handlers[t] ??= []).push(f); },
    setPointerCapture(id) { this.captured.add(id); },
    fire(t, pointerId) { for (const f of handlers[t] ?? []) f({ pointerId, preventDefault() {} }); },
  };
}

test("a second finger neither takes a held control over nor lets go of the first one's push", () => {
  // two fingers on the touch stick: lifting the second zeroed the shared stick, so the first one, still pushing,
  // was not latched by the next release (Codex no-deadman review P2)
  const el = fakeEl();
  const log = [];
  const owner = bindHold(el, (e) => log.push(["down", e.pointerId]), (e) => log.push(["up", e.pointerId]));
  el.fire("pointerdown", 1);
  el.fire("pointerdown", 2);
  assert.equal(owner(), 1);
  el.fire("pointerup", 2);
  el.fire("lostpointercapture", 2);
  assert.deepEqual(log, [["down", 1]]);
  el.fire("pointercancel", 1);
  el.fire("lostpointercapture", 1);
  assert.deepEqual(log, [["down", 1], ["up", 1]]);
  assert.equal(owner(), null);
  el.fire("pointerdown", 2); // free again: the next finger takes it
  assert.equal(owner(), 2);
});

test("a disabled control ignores the press", () => {
  const el = fakeEl();
  el.disabled = true;
  const log = [];
  const owner = bindHold(el, () => log.push("down"), () => log.push("up"));
  el.fire("pointerdown", 1);
  assert.deepEqual(log, []); assert.equal(owner(), null);
});
