// Teleop console (e), docs/plans/2026-12-07-teleop-video-mode.md designs 5 and 6: no confirmation of any kind on any
// console (the user's rule: no deadman, no confirmation in teleop), and video only while it can be watched.
import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createTeleopGate, videoReady } from "../js/gate.js";
import { createFrameTracker } from "../js/frames.js";

const READY = { capabilities: { teleop_video: true }, cameraVisible: true, displayedFrameId: 12 };

test("the gate has no confirmation state: a disarm after video use leaves nothing to confirm", () => {
  const g = createTeleopGate();
  assert.equal(g.setMode("video", true), true);
  assert.equal(g.videoLost(), true); // the vehicle expired the video, the camera left the screen ...
  assert.equal(g.mode, "direct");
  for (const k of ["canSend", "confirmDirect", "needConfirm", "onArmed", "videoUsed"]) assert.equal(k in g, false, k);
});

test("video is selectable only when it is offered, the camera is on screen and a frame was drawn there", () => {
  assert.equal(videoReady(READY), true);
  assert.equal(videoReady({ ...READY, capabilities: { teleop_video: false } }), false);
  assert.equal(videoReady({ ...READY, capabilities: {} }), false);
  assert.equal(videoReady({ ...READY, capabilities: null }), false);
  assert.equal(videoReady({ ...READY, cameraVisible: false }), false);
  assert.equal(videoReady({ ...READY, displayedFrameId: null }), false);
  const g = createTeleopGate();
  assert.equal(g.setMode("video", false), false);
  assert.equal(g.mode, "direct");
  assert.equal(g.setMode("direct"), true);
  assert.equal(g.setMode("bogus", true), false);
});

test("videoLost on direct reports that nothing was lost", () => {
  const g = createTeleopGate();
  assert.equal(g.videoLost(), false);
  assert.equal(g.mode, "direct");
});

test("hiding the camera clears the displayed frame, and a draw scheduled before the hiding never brings it back", () => {
  const queued = [];
  let visible = true;
  const f = createFrameTracker({ raf: (cb) => queued.push(cb), visible: () => visible });
  f.reset(3);
  f.drawn(3, 5);
  queued.shift()();
  assert.equal(f.displayedFrameId, 5);
  f.drawn(3, 6); // drawn, its display callback still pending
  f.hidden();
  visible = false;
  assert.equal(f.displayedFrameId, null);
  queued.shift()(); // the pending callback of frame 6
  assert.equal(f.displayedFrameId, null);
  visible = true;
  assert.equal(f.shouldDraw(3, 6), false); // still only newer frames
  f.drawn(3, 7);
  queued.shift()();
  assert.equal(f.displayedFrameId, 7);
});

test("the page carries no direct-view confirmation and no stored confirmation flags", () => {
  const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");
  const main = readFileSync(new URL("../js/main.js", import.meta.url), "utf8");
  const ui = readFileSync(new URL("../js/ui.js", import.meta.url), "utf8");
  assert.equal(html.includes("direct-confirm"), false);
  assert.equal(html.includes("direct-ok"), false);
  for (const src of [main, ui]) {
    assert.equal(src.includes("confirmDirect"), false);
    assert.equal(src.includes("canSend"), false);
    assert.equal(src.includes("storeFlag(\"console.need_direct_confirm\""), false);
    assert.equal(src.includes("storeFlag(\"console.video_used\""), false);
  }
  // the old keys are cleared once, so a reload of an old page leaves nothing behind
  assert.ok(main.includes("sessionStorage.removeItem(\"console.need_direct_confirm\")"));
  assert.ok(main.includes("sessionStorage.removeItem(\"console.video_used\")"));
});

test("losing video while armed, or with an arm in flight, zeroes the commands and asks for the disarm until a new ARM", () => {
  const main = readFileSync(new URL("../js/main.js", import.meta.url), "utf8");
  const body = main.slice(main.indexOf("function videoLostNow"), main.indexOf("function videoLostNow") + 900);
  assert.ok(body.includes("m.teleop.gate.videoLost()"));
  assert.ok(body.includes("m.teleop.mustDisarm = true"));
  assert.ok(body.includes("pageDisarm("));
  // the camera leaving the screen clears the displayed frame before anything else
  const left = main.slice(main.indexOf("function cameraLeftScreen"), main.indexOf("function cameraLeftScreen") + 400);
  assert.ok(left.indexOf("frames.hidden()") >= 0 && left.indexOf("frames.hidden()") < left.indexOf("videoLostNow"));
});

test("a camera turned off on the vehicle or a picture expired drops the frame id and loses video", () => {
  const src = readFileSync(new URL("../js/main.js", import.meta.url), "utf8");
  assert.match(src, /msg\.kind === "display_off" && String\(msg\.reason \?\? ""\)\.startsWith\("camera_rgb"\)\) cameraWithdrawn\(/);
  const body = src.slice(src.indexOf("function cameraWithdrawn("), src.indexOf("function videoLostNow("));
  assert.match(body, /frames\.hidden\(\);\s*videoLostNow\(why\);/);
  assert.match(src, /if \(cameraExpired\(m\.camera, performance\.now\(\)\)\) \{[^}]*cameraWithdrawn\(/);
});
