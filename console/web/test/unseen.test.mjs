import test from "node:test";
import assert from "node:assert/strict";
import { endWords, stoodOf, unseenOf, unseenWords } from "../js/surveys.js";

test("what the look round left out is counted, and all is said to be seen only where nothing was", () => {
  const maps = [{ folder: "a", build: 1, unseen: [] }, { folder: "a", build: 2 }];
  assert.deepEqual(unseenOf({ survey: { maps } }, { folder: "a", build: 1 }), []);
  assert.equal(unseenOf({ survey: { maps } }, { folder: "a", build: 2 }), null);
  assert.equal(unseenWords(null), ""); // nobody counted: nothing is claimed
  assert.match(unseenWords([]), /다 둘러봤습니다/);
  assert.match(unseenWords([{ why: "no_way" }, { why: "no_way" }]), /2군데.*길을 찾지 못한/);
  assert.match(unseenWords([{ why: "far" }]), /1군데.*두고 온 곳/);
  assert.match(unseenWords(Array(40).fill({ why: "no_way" })), /40군데 이상 있습니다\. 큰 곳부터 지도에 표시했습니다\. $/); // the rest were not sent
  assert.match(unseenWords([{ why: "slow" }]), /1군데.*제시간에 끝나지 않은/);
  assert.match(unseenWords([{ why: "no_way" }, { why: "looked" }, { why: "no_way" }, { why: "new" }]), /4군데.*표시했습니다 \(길을 못 찾음 2, 가려짐 1\)\. $/); // a word of a later truck is not guessed
});

test("what ended the look round early is said, an end with all seen or left is not said twice", () => {
  const of = (explored) => endWords({ survey: { maps: [{ folder: "a", build: 1, explored }] } }, { folder: "a", build: 1 });
  assert.match(of({ end: "partial", ended_by: "budget" }), /일찍 돌아왔습니다\. $/);
  assert.match(of({ end: "partial", ended_by: "match_lost" }), /자리를 맞추지 못해/);
  for (const e of [null, { end: "complete", ended_by: "all_seen" }, { end: "partial", ended_by: "rest_left" }, { end: "partial" }, { end: "closed", ended_by: "budget" }]) assert.equal(of(e), "");
});

test("where the truck stopped short of home is shown, not where a person took over", () => {
  const of = (explored) => stoodOf({ survey: { maps: [{ folder: "a", build: 1, ...(explored ? { explored } : {}) }] } }, { folder: "a", build: 1 });
  assert.deepEqual(of({ end: "return_failed", at: [1, 2] }), [1, 2]);
  for (const e of [null, { end: "complete" }, { end: "drive:left_teleop", at: [1, 2] }, { end: "closed", at: [1, 2] }]) assert.equal(of(e), null);
});
