import { test } from "node:test";
import assert from "node:assert/strict";
import { depthAccepts, depthLegend, emptyDepth } from "../js/depthview.js";

test("the legend comes from the welcome's colours and range", () => {
  const l = depthLegend({ range_m: [0.2, 4], colours: [[255, 0, 0], [0, 0, 255]] });
  assert.equal(l.gradient, "linear-gradient(to right, rgb(255, 0, 0) 0%, rgb(0, 0, 255) 100%)");
  assert.deepEqual([l.near, l.far], ["0.2 m", "4 m"]);
  assert.equal(depthLegend(null), null);
  assert.equal(depthLegend({ range_m: [0.2, 4], colours: [[1, 2, 3]] }), null);
});

test("a decoded frame replaces the shown one only in this session and in order", () => {
  const shown = { ...emptyDepth(), epoch: 2, frameId: 5 };
  assert.equal(depthAccepts(emptyDepth(), { t: "depth", session_epoch: 2, frame_id: 1 }, 2), true);
  assert.equal(depthAccepts(shown, { t: "depth", session_epoch: 2, frame_id: 6 }, 2), true);
  assert.equal(depthAccepts(shown, { t: "depth", session_epoch: 2, frame_id: 5 }, 2), false); // a resend or older
  assert.equal(depthAccepts(shown, { t: "depth", session_epoch: 1, frame_id: 9 }, 2), false); // the old session
  assert.equal(depthAccepts(shown, { t: "depth", session_epoch: 3, frame_id: 1 }, 3), true); // a new session
  assert.equal(depthAccepts(shown, { t: "camera", session_epoch: 2, frame_id: 9 }, 2), false);
});

test("the status table judges the depth only while its window is open; closed, the row is off", async () => {
  const { healthRows } = await import("../js/health.js");
  const W = 10_000;
  const base = {
    nowMs: W + 5_000, welcomeAt: W, link: { up: true, mediaUp: true }, sessionEnding: null,
    caps: { control: true, media: { camera_rgb: { max_hz: 10 }, camera_depth: { max_hz: 5 } } },
    monitor: false, clientId: "me", hasLease: true, state: null, stateAt: null, cameraAt: W + 4_900,
    scanAt: null, scanReceivedAt: null, grid: { present: false, withdrawnReason: null }, standby: null,
    queue: { run: "stopped", stopReason: "시작 전", items: 0 },
  };
  const depth = (rows) => rows.find((r) => r.key === "depth");
  assert.equal(depth(healthRows({ ...base, depth: { open: false, at: null, receivedAt: null } })).level, "off");
  const noDepth = { ...base, caps: { control: true, media: { camera_rgb: { max_hz: 10 } } } };
  assert.equal(depth(healthRows({ ...noDepth, depth: { open: true, at: null, receivedAt: null } })), undefined);
  const fresh = depth(healthRows({ ...base, depth: { open: true, at: W + 4_700, receivedAt: W + 4_900 } }));
  assert.equal(fresh.level, "ok");
  // taken before the welcome but received after it: received, aged by its taken time (Codex plan review P3)
  const old = depth(healthRows({ ...base, depth: { open: true, at: W - 500, receivedAt: W + 4_900 } }));
  assert.equal(old.level, "warn");
  assert.notEqual(old.value, "오지 않음");
});
