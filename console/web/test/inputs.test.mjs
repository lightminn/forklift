import { test } from "node:test";
import assert from "node:assert/strict";
import { hiddenEdge, createInputs } from "../js/inputs.js";
import { createFrameTracker } from "../js/frames.js";
import { padSnapshot } from "../js/inputs.js";

// No deadman since 2026-12-04 (user): any non-neutral control drives, letting go is zero. ``active`` is what the
// console sends in the teleop message's ``deadman`` field.
const pad = (o = {}) => ({ id: "pad", index: 0, axes: [0, 0, 0, 0], triggers: { r2: 0, l2: 0 },
  buttons: { liftUp: false, liftDown: false, stop: false }, ...o });

test("visibility hidden releases and requests disarm", () => {
  const released = [];
  const i = createInputs({ onRelease: (r) => released.push(r) });
  i.setTouch({ x: 0, y: 0.8 });
  assert.equal(i.read().active, true);
  i.visibility(true);
  assert.deepEqual(released, ["hidden"]);
  const r = i.read();
  assert.equal(r.active, false);
  assert.equal(r.speedRatio, 0);
});

test("held touch stays released until let go", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setTouch({ x: 0, y: 0.8 });
  i.focus(false);
  i.focus(true);
  i.setPage(true); // the next frame finds the page visible and focused
  i.setTouch({ x: 0, y: 0.8 });   // same push reported again
  assert.equal(i.read().active, false);
  i.setTouch({ x: 0, y: 0 });
  assert.equal(i.read().active, false);
  i.setTouch({ x: 0, y: 0.8 });   // a new push
  assert.equal(i.read().active, true);
  assert.equal(i.read().speedRatio, 0.8);
});

test("no deadman: a key alone drives and letting go is zero", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ w: true });
  let r = i.read();
  assert.equal(r.active, true); assert.equal(r.speedRatio, 1); assert.equal(r.source, "keyboard");
  i.setKeys({ w: false });
  r = i.read();
  assert.equal(r.active, false); assert.equal(r.speedRatio, 0); assert.equal(r.curvatureRatio, 0); assert.equal(r.liftDir, 0);
});

test("gamepad: R2 forward, L2 back, analog R2 - L2; left stick X steers; R1/L1 and the d-pad lift", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setPad(pad()); // a pad shows neutral once before it drives
  i.setPad(pad({ triggers: { r2: 0.6, l2: 0 } }));
  let r = i.read();
  assert.equal(r.source, "gamepad"); assert.equal(r.active, true);
  assert.ok(Math.abs(r.speedRatio - 0.6) < 1e-9);
  i.setPad(pad({ triggers: { r2: 0.6, l2: 0.9 } }));
  assert.ok(Math.abs(i.read().speedRatio + 0.3) < 1e-9);
  i.setPad(pad({ axes: [-0.5, 0.9, 0.7, 0] }));     // left stick X only; its Y and the right stick do nothing
  r = i.read();
  assert.equal(r.speedRatio, 0); assert.equal(r.curvatureRatio, 0.5);
  i.setPad(pad({ buttons: { liftUp: true, liftDown: false, stop: false } }));
  assert.equal(i.read().liftDir, 1);
  i.setPad(pad({ buttons: { liftUp: false, liftDown: true, stop: false } }));
  assert.equal(i.read().liftDir, -1);
  i.setPad(pad());                                    // both triggers let go, stick centred
  r = i.read();
  assert.equal(r.active, false); assert.equal(r.speedRatio, 0);
});

test("gamepad disconnect releases", () => {
  const released = [];
  const i = createInputs({ onRelease: (r) => released.push(r) });
  i.setPad(pad());
  i.setPad(pad({ triggers: { r2: 1, l2: 0 } }));
  assert.equal(i.read().source, "gamepad"); assert.equal(i.read().speedRatio, 1); // driving
  i.setPad(null);
  assert.deepEqual(released, ["gamepad_lost"]);
  assert.equal(i.read().speedRatio, 0);
});

test("keyboard overrides idle touch; an active gamepad overrides keyboard", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ w: true, d: true });
  let r = i.read();
  assert.equal(r.speedRatio, 1); assert.equal(r.curvatureRatio, -1); assert.equal(r.source, "keyboard");
  i.setPad(pad());
  i.setPad(pad({ triggers: { r2: 0, l2: 0.5 } }));
  r = i.read();
  assert.equal(r.speedRatio, -0.5); assert.equal(r.source, "gamepad");
});

test("space no longer drives", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ " ": true });
  assert.equal(i.read().active, false);
});

test("frame is displayed only after the next animation frame", () => {
  const queue = [];
  const f = createFrameTracker({ raf: (cb) => queue.push(cb) });
  f.reset(1);
  f.drawn(1, 5);
  assert.equal(f.displayedFrameId, null);
  queue.shift()();
  assert.equal(f.displayedFrameId, 5);
});

test("a new session drops the displayed frame and pending callbacks", () => {
  const queue = [];
  const f = createFrameTracker({ raf: (cb) => queue.push(cb) });
  f.reset(1);
  f.drawn(1, 5);
  f.reset(2);
  queue.shift()();
  assert.equal(f.displayedFrameId, null);
  f.drawn(1, 6);  // late frame from the old session
  queue.shift()?.();
  assert.equal(f.displayedFrameId, null);
});

test("a decode that finishes after a newer session is not drawn", () => {
  const queue = [];
  const f = createFrameTracker({ raf: (cb) => queue.push(cb) });
  f.reset(1);
  // decode of (1, 8) starts; meanwhile the vehicle restarts and (2, 1) is drawn
  f.reset(2);
  assert.equal(f.shouldDraw(2, 1), true);
  f.drawn(2, 1); queue.shift()();
  assert.equal(f.shouldDraw(1, 8), false);   // old session's decode completes late
  assert.equal(f.shouldDraw(2, 1), false);   // not newer than what is shown
  assert.equal(f.shouldDraw(2, 2), true);
});

test("padSnapshot: triggers are analog values, buttons from .pressed, R1/L1 and the d-pad lift", () => {
  const off = { pressed: false, value: 0 }, on = { pressed: true, value: 1 };
  const raw = { id: "pad", connected: true, mapping: "standard", axes: [0, 0, 0, 0], buttons: Array.from({ length: 17 }, () => off) };
  let p = padSnapshot(raw);
  assert.deepEqual(p.triggers, { r2: 0, l2: 0 });
  assert.equal(p.buttons.liftUp, false);
  raw.buttons = raw.buttons.map((b, i) => (i === 7 ? { pressed: true, value: 0.42 } : i === 6 ? { pressed: false, value: 0.1 } : b));
  p = padSnapshot(raw);
  assert.ok(Math.abs(p.triggers.r2 - 0.42) < 1e-9); assert.ok(Math.abs(p.triggers.l2 - 0.1) < 1e-9);
  for (const [idx, key] of [[5, "liftUp"], [12, "liftUp"], [4, "liftDown"], [13, "liftDown"], [1, "stop"]]) {
    raw.buttons = Array.from({ length: 17 }, (_, i) => (i === idx ? on : off));
    assert.equal(padSnapshot(raw).buttons[key], true, `button ${idx}`);
  }
  raw.buttons = Array.from({ length: 17 }, (_, i) => (i === 7 ? { pressed: false, value: Number.NaN } : off));
  assert.equal(padSnapshot(raw).triggers.r2, 0);
  assert.equal(padSnapshot(null), null);
  assert.equal(padSnapshot({ ...raw, mapping: "" }), null);  // non-standard layout is ignored
});

test("switching to another gamepad releases like a disconnect", () => {
  const released = [];
  const i = createInputs({ onRelease: (r) => released.push(r) });
  i.setPad(pad({ id: "pad A", index: 0 }));
  i.setPad(pad({ id: "pad A", index: 0, triggers: { r2: 1, l2: 0 } }));
  assert.equal(i.read().active, true);
  i.setPad(pad({ id: "pad B", index: 1, triggers: { r2: 1, l2: 0 } }));
  assert.deepEqual(released, ["gamepad_lost"]);
  assert.equal(i.read().active, false); // B's held trigger counts only after it is let go
  i.setPad(pad({ id: "pad B", index: 1 }));
  i.read();
  i.setPad(pad({ id: "pad B", index: 1, triggers: { r2: 1, l2: 0 } }));
  assert.equal(i.read().active, true);
});

test("padSnapshot keeps the gamepad index", () => {
  const off = { pressed: false, value: 0 };
  const raw = { id: "pad", index: 2, connected: true, mapping: "standard", axes: [0, 0, 0, 0], buttons: Array.from({ length: 17 }, () => off) };
  assert.equal(padSnapshot(raw).index, 2);
});

test("a disconnect event for the pad in use releases even if it reconnects before the next poll", () => {
  const released = [];
  const i = createInputs({ onRelease: (r) => released.push(r) });
  i.setPad(pad({ id: "pad A", index: 0 }));
  i.setPad(pad({ id: "pad A", index: 0, triggers: { r2: 1, l2: 0 } }));
  assert.equal(i.read().speedRatio, 1); // driving
  i.padDisconnected(0);
  assert.equal(i.read().speedRatio, 0);
  assert.deepEqual(released, ["gamepad_lost"]);
  i.setPad(pad({ id: "pad A", index: 0, triggers: { r2: 1, l2: 0 } })); // same index again
  assert.equal(i.read().active, false);
});

test("a frame drawn while the camera is not on screen never counts as displayed", () => {
  const queue = [];
  let visible = false;
  const f = createFrameTracker({ raf: (cb) => queue.push(cb), visible: () => visible });
  f.reset(1);
  f.drawn(1, 5); // camera window collapsed, scrolled away or another view open
  queue.shift()?.();
  assert.equal(f.displayedFrameId, null);
  visible = true;
  f.drawn(1, 6);
  visible = false; // hidden before the next animation frame: still not seen
  queue.shift()?.();
  assert.equal(f.displayedFrameId, null);
  visible = true;
  f.drawn(1, 7);
  queue.shift()();
  assert.equal(f.displayedFrameId, 7);
});

test("hiding the controls releases every source until each is let go", () => {
  const released = [];
  const i = createInputs({ onRelease: (r) => released.push(r) });
  i.setKeys({ w: true });
  assert.equal(i.read().active, true);
  i.controlsHidden();
  assert.deepEqual(released, ["controls_hidden"]);
  assert.equal(i.read().active, false); // still held, but latched off
  i.setKeys({ w: false });
  i.read();
  i.setKeys({ w: true });
  assert.equal(i.read().active, true);
});

test("only controls that were on screen and left it release; a page opening elsewhere does not", () => {
  // the first frame of a page opened on another tab used to count as 'hidden', which
  // latched the keyboard until its first press was let go (C3 live run)
  assert.equal(hiddenEdge(null, false), false);
  assert.equal(hiddenEdge(null, true), false);
  assert.equal(hiddenEdge(true, false), true);
  assert.equal(hiddenEdge(false, false), false);
  assert.equal(hiddenEdge(true, true), false);
});

test("a release latches only what is held: the next press after letting everything go counts", () => {
  // tab switches released the inputs while no key was down, and the keyboard then
  // ignored its whole first press (C3 live run, 2026-10-17)
  const i = createInputs({ onRelease: () => {} });
  i.controlsHidden();
  i.setKeys({ w: true });
  assert.equal(i.read().active, true);
  assert.equal(i.read().speedRatio, 1);
  // still latched when it was held at the release (a blur can swallow the keyup)
  i.focus(false);
  assert.equal(i.read().active, false);
  i.setPage(true); // focus back, seen by the next frame
  i.setKeys({ w: false });
  i.setKeys({ s: true });
  assert.equal(i.read().active, true);
  assert.equal(i.read().speedRatio, -1);
});

test("while the page is not visible and focused nothing drives, and a trigger pressed meanwhile waits for a release", () => {
  // an arm reply can land after a blur (Codex no-deadman review P2): the pad's last sample was neutral at the blur
  const i = createInputs({ onRelease: () => {} });
  i.setPad(pad());
  i.setPage(false);
  i.setPad(pad({ triggers: { r2: 0.9, l2: 0 } }));
  let r = i.read();
  assert.equal(r.active, false); assert.equal(r.speedRatio, 0);
  i.setPage(true);
  i.setPad(pad({ triggers: { r2: 0.9, l2: 0 } })); // still held when the page is back
  assert.equal(i.read().active, false);
  i.setPad(pad());
  i.setPad(pad({ triggers: { r2: 0.7, l2: 0 } })); // a new press
  r = i.read();
  assert.equal(r.active, true); assert.equal(r.speedRatio, 0.7);
});

test("a key held at a release ignores only its own auto-repeat; its keyup or a fresh press counts, other keys and touch are not blocked", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ w: true });
  i.focus(false); // the keyup of W may never come
  i.setPage(true); // focus back, seen by the next frame
  i.setKeys({ w: true }, { repeat: true }); // W still down: its auto-repeat
  assert.equal(i.read().active, false);
  i.setTouch({ x: 0, y: 0.5 }); // the touch stick is not hidden behind the latched W
  assert.equal(i.read().source, "touch"); assert.equal(i.read().speedRatio, 0.5);
  i.setTouch({ x: 0, y: 0 });
  i.setKeys({ s: true }); // another key drives at once
  assert.equal(i.read().speedRatio, -1);
  i.setKeys({ s: false });
  i.setKeys({ w: true }); // a fresh press of W (not a repeat): it was let go meanwhile
  assert.equal(i.read().active, true); assert.equal(i.read().speedRatio, 1);
});

test("back from a hidden tab the pad must show neutral once, though no frame polled it while hidden", () => {
  // a hidden tab runs no frames: the trigger pressed meanwhile is first seen on the frame that comes back
  // (Codex no-deadman review r2 P2)
  const i = createInputs({ onRelease: () => {} });
  i.setPage(true);
  i.setPad(pad());
  i.visibility(true); // last sample neutral: nothing latched by the release itself
  i.setPage(true); // the first frame back
  i.setPad(pad({ triggers: { r2: 0.8, l2: 0 } }));
  assert.equal(i.read().active, false);
  i.setPad(pad());
  i.setPad(pad({ triggers: { r2: 0.8, l2: 0 } }));
  assert.equal(i.read().active, true);
});

test("an auto-repeat never starts a key this page did not see go down (pressed in a text field, then focus moved)", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ w: true }, { repeat: true });
  assert.equal(i.read().active, false);
  i.setKeys({ w: true }); // its own fresh press
  i.setKeys({ w: true }, { repeat: true }); // and that press's repeats keep it
  assert.equal(i.read().speedRatio, 1);
});

test("controls that cancel out command nothing and are not a live input (A+D, W+S, both triggers alike)", () => {
  // the console would otherwise send deadman true with every ratio 0, which a drive profile reads as its hold
  // (Codex no-deadman review r3 P2)
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ a: true, d: true });
  assert.equal(i.read().active, false);
  i.setKeys({ a: false, d: false, w: true, s: true });
  assert.equal(i.read().active, false);
  i.setKeys({ w: false, s: false });
  i.setPad(pad());
  i.setPad(pad({ triggers: { r2: 1, l2: 1 } }));
  assert.equal(i.read().active, false);
  i.setPad(pad({ triggers: { r2: 1, l2: 1 }, axes: [0.5, 0, 0, 0] })); // steering on top counts again
  assert.equal(i.read().active, true);
});

test("a pad that appears already pressed, or whose trigger was pulled since its last sample at a release, waits for neutral", () => {
  // the pad is sampled once a frame: a release with a neutral last sample said nothing of the trigger pulled since
  // (Codex no-deadman review r5 P2)
  const i = createInputs({ onRelease: () => {} });
  i.setPad(pad({ triggers: { r2: 0.8, l2: 0 } })); // first sample already pulled
  assert.equal(i.read().active, false);
  i.setPad(pad());
  i.controlsHidden(); // last sample neutral
  i.setPad(pad({ triggers: { r2: 0.8, l2: 0 } }));
  assert.equal(i.read().active, false);
  i.setPad(pad());
  i.setPad(pad({ triggers: { r2: 0.8, l2: 0 } }));
  assert.equal(i.read().active, true);
});

test("a pad waiting for neutral does not hide the keyboard or the touch stick", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setPad(pad({ axes: [0.09, 0, 0, 0] })); // connected with the stick just past its deadzone
  i.setKeys({ w: true });
  assert.equal(i.read().source, "keyboard"); assert.equal(i.read().speedRatio, 1);
  i.setKeys({ w: false });
  i.setTouch({ x: 0, y: 0.5 });
  assert.equal(i.read().source, "touch"); assert.equal(i.read().speedRatio, 0.5);
});

// Teleop degraded parts plan 2.8: the fore-aft controls' real release, per device -- the console sends it as
// drive_input_released (true / false / null) so a DEGRADE bridge's halved cap ends only when the operator let go.
test("drive released: W held while S goes down and up stays held; both up is released", () => {
  const i = createInputs({ onRelease: () => {} });
  assert.equal(i.read().driveReleased, true);
  i.setKeys({ w: true });
  i.setKeys({ s: true });
  assert.equal(i.read().speedRatio, 0); // W+S cancel out ...
  assert.equal(i.read().driveReleased, false); // ... but nothing was let go
  i.setKeys({ s: false });
  assert.equal(i.read().driveReleased, false);
  i.setKeys({ w: false });
  assert.equal(i.read().driveReleased, true);
});

test("drive released: steering or forks alone do not count as the drive input", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ a: true, r: true });
  assert.equal(i.read().active, true);
  assert.equal(i.read().driveReleased, true);
});

test("drive released: a trigger in its deadzone is released, past it is held, a latched pad still counts", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setPad(pad({ triggers: { r2: 0.6, l2: 0 } })); // appears pressed: latched, not driving
  assert.equal(i.read().active, false);
  assert.equal(i.read().driveReleased, false);
  i.setPad(pad({ triggers: { r2: 0.03, l2: 0.02 } }));
  assert.equal(i.read().driveReleased, true);
  i.setPad(pad({ triggers: { r2: 0, l2: 0.4 } }));
  assert.equal(i.read().driveReleased, false);
});

test("drive released: a finger on the stick is held even at its centre", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setTouch({ stick: true, x: 0, y: 0 });
  assert.equal(i.read().driveReleased, false);
  i.setTouch({ stick: false, x: 0, y: 0 });
  assert.equal(i.read().driveReleased, true);
});

test("drive released: unknown while the page is not live and after a release took W held", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setKeys({ w: true });
  i.focus(false);
  assert.equal(i.read().driveReleased, null); // the page is not live: its keys are unknown
  i.focus(true);
  i.setPage(true);
  assert.equal(i.read().driveReleased, null); // W's keyup may have been lost while blurred
  i.setKeys({ w: true }, { repeat: true }); // an auto-repeat this page did not see begin: W is physically down
  assert.equal(i.read().active, false);
  assert.equal(i.read().driveReleased, false);
  i.setKeys({ w: false });
  assert.equal(i.read().driveReleased, true);
});

test("video loss latch: each input held then counts again only once let go (Codex impl r3 P2-2)", () => {
  const released = [];
  const i = createInputs({ onRelease: (r) => released.push(r) });
  i.setKeys({ w: true, s: true });
  assert.equal(i.read().speedRatio, 0); // W and S together: zero
  i.latch("video_lost");
  assert.deepEqual(released, []); // not a release: the page asks for the disarm itself
  i.setKeys({ s: false }); // S let go, W still held through the loss
  i.setKeys({ w: true }, { repeat: true }); // its auto-repeat never starts it again
  assert.equal(i.read().speedRatio, 0);
  assert.equal(i.read().driveReleased, false); // but the drive input is reported as not released
  i.setKeys({ w: false });
  i.setKeys({ w: true }); // a fresh press counts
  assert.equal(i.read().speedRatio, 1);
});

test("R1 and L1 together are no lift and not a release; the lift release needs every lift control up (item 6)", () => {
  const i = createInputs({ onRelease: () => {} });
  i.setPad(pad());
  assert.equal(i.read().liftReleased, true);
  i.setPad(pad({ buttons: { liftUp: true, liftDown: true, stop: false } }));
  let r = i.read();
  assert.equal(r.liftDir, 0); assert.equal(r.liftReleased, false);
  i.setPad(pad({ buttons: { liftUp: true, liftDown: false, stop: false } }));  // L1 let go, R1 still held
  r = i.read();
  assert.equal(r.liftDir, 1); assert.equal(r.liftReleased, false);
  i.setPad(pad());
  i.setKeys({ r: true, f: true });
  r = i.read();
  assert.equal(r.liftDir, 0); assert.equal(r.liftReleased, false);
});
