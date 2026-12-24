import test from "node:test";
import assert from "node:assert/strict";
import { unseenOf, unseenWords } from "../js/surveys.js";

test("what the look round left out is counted, and all is said to be seen only where nothing was", () => {
  const maps = [{ folder: "a", build: 1, unseen: [] }, { folder: "a", build: 2 }];
  assert.deepEqual(unseenOf({ survey: { maps } }, { folder: "a", build: 1 }), []);
  assert.equal(unseenOf({ survey: { maps } }, { folder: "a", build: 2 }), null);
  assert.equal(unseenWords(null), ""); // nobody counted: nothing is claimed
  assert.match(unseenWords([]), /다 둘러봤습니다/);
  assert.match(unseenWords([{ why: "no_way" }, { why: "no_way" }]), /2군데.*길을 찾지 못한/);
  assert.match(unseenWords([{ why: "far" }]), /1군데.*두고 온 곳/);
  assert.doesNotMatch(unseenWords([{ why: "no_way" }, { why: "looked" }]), /길을 찾지 못한|가려진/);
});
