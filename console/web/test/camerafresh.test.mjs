import { test } from "node:test";
import assert from "node:assert/strict";
import { CAMERA_STALE_MS, cameraExpired, cameraTakenAt } from "../js/camerafresh.js";

test("a picture's time is its arrival less its age at send", () => {
  assert.equal(cameraTakenAt(10_000, 0.25), 9_750);
  assert.equal(cameraTakenAt(10_000, undefined), 10_000); // no age (Isaac): its arrival
  assert.equal(cameraTakenAt(10_000, -1), 10_000);
});

test("an aged picture is cleared past the limit; one without age_s never is", () => {
  const cam = { bitmap: {}, lastAt: cameraTakenAt(10_000, 0.2), aged: true };
  assert.equal(cameraExpired(cam, 9_800 + CAMERA_STALE_MS), false);
  assert.equal(cameraExpired(cam, 9_800 + CAMERA_STALE_MS + 1), true);
  assert.equal(cameraExpired({ ...cam, aged: false }, 60_000), false);
  assert.equal(cameraExpired({ ...cam, bitmap: null }, 60_000), false); // nothing shown: nothing to clear
});

test("a resent old picture arrives already expired", () => {
  const cam = { bitmap: {}, lastAt: cameraTakenAt(10_000, 3.0), aged: true };
  assert.equal(cameraExpired(cam, 10_000), true);
});
