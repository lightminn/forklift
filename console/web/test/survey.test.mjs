import { test } from "node:test";
import assert from "node:assert/strict";
import { explorerLine, START_WAIT_S, STILL_HINT, surveyCard, surveyRequest } from "../js/survey.js";

const view = (over = {}) => ({ state: "ready", folder: "office_s1", file: "survey.jsonl", marks: 0, marked: [],
  mark_ids: ["M1", "M2", "M3"], scans: 0, scan_rx_error: null, dropped: 0, write_errors: 0, record: null, ...over });

test("no survey in the state: no card", () => {
  assert.equal(surveyCard(undefined).visible, false);
  assert.equal(surveyCard(null).visible, false);
});

test("before the start only [조사 시작], enabled with the lease", () => {
  const c = surveyCard(view(), { hasLease: true });
  assert.deepEqual(c.buttons.map((b) => [b.kind, b.enabled]), [["survey_start", true]]);
  const off = surveyCard(view(), { hasLease: false });
  assert.equal(off.buttons[0].enabled, false);
  assert.ok(off.lease);
});

test("started: one button per mark in place (a pressed one disabled), then the end; the start wait counts down", () => {
  const c = surveyCard(view({ state: "started", marks: 1, marked: ["M2"], scans: 40 }),
    { hasLease: true, startedAtMs: 1000, nowMs: 2500 });
  assert.deepEqual(c.buttons.map((b) => [b.mark ?? b.kind, b.enabled]),
    [["M1", true], ["M2", false], ["M3", true], ["survey_end", true]]);
  assert.equal(c.buttons[1].label, "M2 ✓");
  assert.equal(c.counts, "표시 1/3 · 스캔 40");
  assert.equal(c.wait, `${START_WAIT_S - 1} 초 그대로 두세요`);
  const later = surveyCard(view({ state: "started" }), { hasLease: true, startedAtMs: 1000, nowMs: 1000 + START_WAIT_S * 1000 });
  assert.equal(later.wait, "출발");
  const unknown = surveyCard(view({ state: "started" }), { hasLease: true });
  assert.equal(unknown.wait, null); // a page opened after the start does not invent a countdown
  assert.equal(c.hint, STILL_HINT);
  assert.equal(surveyCard(view(), { hasLease: true }).hint, null);
});

test("a press waiting for its answer holds every button", () => {
  const c = surveyCard(view({ state: "started" }), { hasLease: true, pending: true });
  assert.ok(c.buttons.length === 4 && c.buttons.every((b) => !b.enabled));
});

test("a supplement drive (no marks) shows the end only", () => {
  const c = surveyCard(view({ state: "started", mark_ids: [] }), { hasLease: true });
  assert.deepEqual(c.buttons.map((b) => b.kind), ["survey_end"]);
});

test("ended: complete or not, from the recorder's close result; problems are listed", () => {
  const ok = surveyCard(view({ state: "ended", record: { complete: true } }));
  assert.equal(ok.result.cls, "ok");
  assert.equal(ok.buttons.length, 0);
  const bad = surveyCard(view({ state: "ended", record: { complete: false }, dropped: 2, write_errors: 1 }));
  assert.equal(bad.result.cls, "warn"); // a map is made of it all the same
  assert.deepEqual(bad.problems, ["버린 줄 2", "쓰기 오류 1"]);
});

test("the button's request: start and end bare, a mark with its id, nothing else", () => {
  assert.deepEqual(surveyRequest({ survey: "survey_start" }), { kind: "survey_start", fields: {} });
  assert.deepEqual(surveyRequest({ survey: "survey_mark", mark: "M2" }), { kind: "survey_mark", fields: { mark: "M2" } });
  assert.equal(surveyRequest({ survey: "survey_mark" }), null);
  assert.equal(surveyRequest({ part: "lidar" }), null);
  assert.equal(surveyRequest(undefined), null);
});

test("the autonomous survey's [자동 탐사]: in its place before the end, enabled after the last mark, gives up the lease", () => {
  const off = surveyCard(view({ state: "started" }), { hasLease: true });
  assert.ok(!off.buttons.some((b) => b.kind === "explore_handoff"));
  const early = surveyCard(view({ state: "started", explore: true, marked: ["M1", "M2"] }), { hasLease: true });
  assert.deepEqual(early.buttons.map((b) => b.kind), ["survey_mark", "survey_mark", "survey_mark", "explore_handoff", "survey_end"]);
  assert.equal(early.buttons[3].enabled, false);
  // no mark at all: the survey starts at the T (the marks only measure the map against the tape)
  assert.equal(surveyCard(view({ state: "started", explore: true, marked: [] }), { hasLease: true }).buttons[3].enabled, true);
  assert.equal(early.buttons[3].enabled, false);
  const ready = surveyCard(view({ state: "started", explore: true, marked: ["M1", "M2", "M3"] }), { hasLease: true });
  assert.equal(ready.buttons[3].enabled, true);
  assert.equal(ready.buttons[3].label, "자동 탐사");
  assert.equal(surveyCard(view({ state: "started", explore: true, marked: ["M1", "M2", "M3"] })).buttons[3].enabled, false);
  assert.deepEqual(surveyRequest({ survey: "explore_handoff" }), { kind: "lease_release", fields: { handoff: "explore" } });
});

test("while the explorer drives, the card says unseen floor does not hold the truck", () => {
  const card = (on) => surveyCard(view({ state: "started", explore: true, explore_unseen_shown: on }), { hasLease: false });
  assert.deepEqual(card(true).problems, ["라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요"]);
  assert.deepEqual(card(false).problems, []);
  assert.deepEqual(card(undefined).problems, []);
});

test("an autonomous survey that ended unsure of its position says so; a sure one or none says nothing", () => {
  const card = (explore_end) => surveyCard(view({ state: "started", explore: true, explore_end }), { hasLease: true });
  assert.deepEqual(card({ uncertain: true, path_since_match_m: 12.84 }).problems,
    ["위치 불확실 (마지막 확인 뒤 12.8 m 이동) · 차가 시작 T 에 섰는지 눈으로 확인하고 맞추세요"]);
  assert.deepEqual(card({ uncertain: true, path_since_match_m: null }).problems,
    ["위치 불확실 · 차가 시작 T 에 섰는지 눈으로 확인하고 맞추세요"]);
  assert.deepEqual(card({ uncertain: false, path_since_match_m: 0.4 }).problems, []);
  assert.deepEqual(card(null).problems, []);
});

test("an autonomous survey that does not match its looks says so; one that does says nothing", () => {
  const card = (explore_pose) => surveyCard(view({ state: "started", explore: true, explore_pose }), { hasLease: true });
  assert.equal(card("odom").problems.length, 1);
  assert.match(card("odom").problems[0], /정합 없이/);
  assert.deepEqual(card("match").problems, []);
  assert.deepEqual(card(null).problems, []);
});

const explorer = (over = {}) => ({ state: "waiting", end: null, code: null, handed_back: null, holds_start: false,
  late: false, ...over });
const auto = (state, x, over = {}) => surveyCard(view({ state, explore: true, explorer: explorer(x), ...over }), { hasLease: true });

test("an explorer this console started: [조사 시작] waits until it is attached, a minute at most", () => {
  const starting = auto("ready", { state: "starting", holds_start: true });
  assert.equal(starting.buttons[0].enabled, false);
  assert.match(starting.explorer.text, /준비 중/);
  const late = auto("ready", { state: "starting", late: true });
  assert.equal(late.buttons[0].enabled, true);
  assert.match(late.explorer.text, /손으로 조사/);
  const ready = auto("ready", { state: "attached" });
  assert.equal(ready.buttons[0].enabled, true);
  assert.equal(ready.explorer.text, "자동 탐사 준비됨 · 시작 T 에 세우고 [조사 시작]");
  assert.equal(surveyCard(view({ explore: true }), { hasLease: true }).explorer, null); // one run from a terminal
});

test("[자동 탐사] needs the explorer waiting for the truck", () => {
  const all = { marked: ["M1", "M2", "M3"] };
  assert.equal(auto("started", {}, all).buttons[3].enabled, true);
  assert.equal(auto("started", { state: "attached" }, all).buttons[3].enabled, false);
  assert.equal(auto("started", { state: "ended", end: "no_start_pose" }, all).buttons[3].enabled, false);
  assert.match(auto("started", { state: "driving" }, all).explorer.text, /멈추려면 STOP/);
});

test("after a STOP the survey is the person's to go on with: [자동 탐사] once more", () => {
  const all = { marked: ["M1", "M2", "M3"] };
  const card = auto("started", { state: "driving", waits: "person" }, all);
  assert.equal(card.buttons[3].enabled, true);
  assert.equal(card.explorer.text, "자동 탐사가 멈춰 있습니다 · 이어 가려면 STOP 을 풀고 조종 권한을 잡은 뒤 [자동 탐사]");
});

test("a driving explorer that stands and waits says for what, and that it goes on by itself", () => {
  const line = auto("started", { state: "driving", waits: "scans" }).explorer;
  assert.equal(line.cls, "warn");
  assert.equal(line.text, "자동 탐사가 멈춰 기다립니다: 라이다 스캔 · 돌아오면 스스로 이어 갑니다");
  assert.match(auto("started", { state: "attached", waits: "pose" }).explorer.text, /바퀴로 잰 위치를 기다립니다/);
});

test("why the explorer ended, in the operator's words, with what to do next", () => {
  const end = (e, over = {}, sv = {}) => explorerLine(view({ state: "started", explorer: explorer({ state: "ended", end: e, ...over }), ...sv }));
  const home = { explore_end: { uncertain: false } };
  const done = end("complete", { handed_back: true }, home);
  assert.equal(done.cls, "ok");
  assert.equal(done.text, "자동 탐사 끝 · 시작 T 로 돌아왔습니다 · 조종 권한을 잡고 시작 T 에 맞춘 뒤 2 초 멈췄다가 [조사 끝]");
  const unsure = end("complete", { handed_back: true }, { explore_end: { uncertain: true } });
  assert.equal(unsure.cls, "warn");
  assert.doesNotMatch(unsure.text, /돌아왔습니다/); // the position line says to look
  const untold = end("complete", { handed_back: true }); // its lease ran out: its word on the position never came
  assert.equal(untold.cls, "warn");
  assert.doesNotMatch(untold.text, /돌아왔습니다/);
  assert.match(untold.text, /시작 T 와 맞는지 눈으로 확인하세요/);
  assert.match(end("partial").text, /다 보지는 못함/);
  assert.match(end("partial", { handed_back: false }).text, /확인하지 못했습니다/);
  assert.match(end("drive:left_teleop").text, /^자동 탐사가 멈췄습니다: 조종이 끊김\(STOP/);
  assert.match(end("return_failed").text, /돌아오는 길을 찾지 못함.*\[조사 끝\]$/);
  assert.match(end("exited", { code: 1 }).text, /도중에 꺼짐 \(exit 1\)/);
  assert.match(end("some_new_end").text, /some_new_end/);
  assert.match(end("not_started", {}, { state: "ready" }).text, /\[조사 모드\]/);
  assert.equal(end("survey_ended_before_handoff", {}, { state: "ended" }).text, "자동 탐사 없이 조사를 끝냈습니다");
  assert.equal(end("complete", {}, { state: "ended", ...home }).text, "자동 탐사 끝 · 시작 T 로 돌아왔습니다");
});
