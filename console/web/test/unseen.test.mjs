import test from "node:test";
import assert from "node:assert/strict";
import { stoodOf, unseenOf, unseenWords } from "../js/surveys.js";

test("what the look round left out is counted, and all is said to be seen only where nothing was", () => {
  const maps = [{ folder: "a", build: 1, unseen: [] }, { folder: "a", build: 2 }];
  assert.deepEqual(unseenOf({ survey: { maps } }, { folder: "a", build: 1 }), []);
  assert.equal(unseenOf({ survey: { maps } }, { folder: "a", build: 2 }), null);
  assert.equal(unseenWords(null), ""); // nobody counted: nothing is claimed
  assert.match(unseenWords([]), /다 둘러봤습니다/);
  assert.match(unseenWords([{ why: "no_way" }, { why: "no_way" }]), /2군데.*길을 찾지 못한/);
  assert.match(unseenWords([{ why: "far" }]), /1군데.*두고 온 곳/);
  assert.match(unseenWords(Array(40).fill({ why: "no_way" })), /40군데 이상 있습니다\. 큰 곳부터 지도에 표시했습니다\. $/); // the rest were not sent
  assert.doesNotMatch(unseenWords([{ why: "no_way" }, { why: "looked" }]), /길을 찾지 못한|가려진/);
});

test("where the truck stopped short of home is shown, not where a person took over", () => {
  const of = (explored) => stoodOf({ survey: { maps: [{ folder: "a", build: 1, ...(explored ? { explored } : {}) }] } }, { folder: "a", build: 1 });
  assert.deepEqual(of({ end: "return_failed", at: [1, 2] }), [1, 2]);
  for (const e of [null, { end: "complete" }, { end: "drive:left_teleop", at: [1, 2] }, { end: "closed", at: [1, 2] }]) assert.equal(of(e), null);
});
