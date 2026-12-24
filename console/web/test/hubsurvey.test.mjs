import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { hubReplyText, hubRequest, hubView, surveyFlow, surveyVariant } from "../js/hub.js";
import { surveyCard, surveyRequest } from "../js/survey.js";

// drive to a spot PR-E (docs/plans/2026-12-22-drive-to-spot.md D7): the hub's survey -> map -> drive flow on the page
const BASE = { t: "hub_status", mode: "teleop", default_mode: "teleop", epoch: 3, modes: ["teleop", "bench"],
               previous_mode: null, child: { mode: "teleop", pid: 10, port: 8770, since: null, listening: true, stopping: false },
               switching: null, failed: null, last_exit: null, last_stop: null, lease_holder: null,
               teleop_variant: null, previous_variant: null,
               survey: { problem: null, site: { site: "office", zone: [-0.5, 3.5, -1, 1.5], problem: null },
                         drive_map: { ready: false, problem: "no_drive_map" }, build: null } };
const st = (over = {}, survey = {}) => ({ ...BASE, ...over, survey: { ...BASE.survey, ...survey } });

test("no survey settings: no flow", () => {
  assert.equal(surveyFlow({ ...BASE, survey: null }), null);
  assert.equal(surveyFlow(null), null);
});

test("the survey entry needs a name the recorder takes; the drive entry a drive map that reads", () => {
  const f = surveyFlow(st(), { clientId: "me" });
  assert.equal(f.site, "현장 office · 구역 x −0.50…3.50 m, y −1.00…1.50 m");
  assert.equal(f.nameOk("room"), true);
  assert.equal(f.nameOk("_room"), false);
  assert.equal(f.nameOk(""), false);
  assert.equal(f.survey.disabled, false);
  assert.equal(f.drive.disabled, true);
  assert.match(f.drive.title, /지도/);
  const ready = surveyFlow(st({}, { drive_map: { ready: true, problem: null } }), { clientId: "me" });
  assert.equal(ready.drive.disabled, false);
  const unconfigured = surveyFlow(st({}, { problem: "survey_not_configured" }), { clientId: "me" });
  assert.equal(unconfigured.survey.disabled, true);
  assert.match(unconfigured.survey.title, /설정/);
  assert.equal(surveyFlow(st({ lease_holder: "other" }), { clientId: "me" }).survey.disabled, true);
  assert.equal(surveyFlow(st(), { clientId: "me", live: false }).survey.disabled, true);
});

test("a running build: its progress and nothing to press; a switch is held", () => {
  const b = { state: "running", folder: "room_s1", started: 100, tail: ["first mapping"], exit: null, result: null };
  const f = surveyFlow(st({ mode: "off", child: null }, { build: b }), { clientId: "me", nowS: 130 });
  assert.equal(f.build.line, "지도 만드는 중 (room_s1) · 30 s · first mapping");
  assert.equal(f.build.tone, "wait");
  assert.equal(f.build.go, null);
  assert.equal(f.survey.disabled, true);
});

test("a finished build: a drivable map offers the drive mode with its warnings; a refused one says why on top", () => {
  const ok = { state: "done", folder: "room_s1", started: 100, tail: [], exit: 5,
               result: { drivable: true, folder: "room_s1", build: 1, refusals: [], report_sha256: "ab",
                         warnings: [{ what: "l4_failed", source: "survey" }] } };
  const f = surveyFlow(st({ mode: "off", child: null }, { build: ok }), { clientId: "me" });
  assert.equal(f.build.tone, "ok");
  assert.match(f.build.line, /지도 완성/);
  assert.deepEqual(f.build.warnings, ["시작 위치 확인(L4) 실패"]);
  assert.deepEqual(f.build.go, { label: "이 지도로 이동 모드", disabled: false,
                                 build: { folder: "room_s1", build: 1, report_sha256: "ab" } });
  const bad = { ...ok, exit: 1, result: { drivable: false, folder: "room_s1", build: 1, warnings: [],
                                          refusals: [{ what: "mapping_failed", fix: "rebuild" }] } };
  const g = surveyFlow(st({ mode: "off", child: null }, { build: bad }), { clientId: "me" });
  assert.equal(g.build.tone, "bad");
  assert.equal(g.build.line, "지도를 만들지 못함 (room_s1) · mapping_failed");
  const lost = { ...bad, result: { ...bad.result, refusals: [{ what: "survey_changed", fix: "resurvey" }] } };
  assert.equal(surveyFlow(st({ mode: "off", child: null }, { build: lost }), { clientId: "me" }).build.line,
               "지도를 만들지 못함 (room_s1) · survey_changed · 다시 조사");
  assert.equal(g.build.go, null);
});

test("a build that failed is made again from its own folder with one press", () => {
  const result = (r) => ({ state: "done", folder: "room_s1", started: 100, tail: [], exit: 1,
                           result: { folder: "room_s1", build: 1, warnings: [], refusals: [], ...r } });
  const bad = result({ drivable: false, refusals: [{ what: "hub_build_error", fix: "rebuild" }] });
  const off = { mode: "off", child: null };
  const again = surveyFlow(st(off, { build: bad }), { clientId: "me" }).build.again;
  assert.deepEqual(again, { label: "다시 만들기", disabled: false, folder: "room_s1", title: "" });
  // a map to drive on keeps its card, warnings or not: another build that failed would take it (Codex)
  const warned = result({ drivable: true, warnings: [{ what: "drive_area_zone_only" }] });
  assert.equal(surveyFlow(st(off, { build: warned }), { clientId: "me" }).build.again, null);
  // not while a survey records, another page holds the truck or the hub is away; a running console is turned off for it, and
  // the button says so
  const at = (over, opt = {}) => surveyFlow(st(over, { build: bad }), { clientId: "me", ...opt }).build.again;
  assert.equal(at({ teleop_variant: { kind: "survey", name: "room2" } }).disabled, true);
  assert.equal(at({ lease_holder: "other" }).disabled, true);
  assert.equal(at(off, { live: false }).disabled, true);
  assert.deepEqual([at({}).disabled, at({}).label], [false, "모드를 끄고 다시 만들기"]);
  const running = { state: "running", folder: "room_s1", started: 100, tail: [], exit: null, result: null };
  assert.equal(surveyFlow(st(off, { build: running }), { clientId: "me" }).build.again, null);
});

test("the running teleop variant is not the plain teleop: the plain mode can be pressed, the line says which", () => {
  const v = hubView(st({ teleop_variant: { kind: "survey", name: "room" } }), { clientId: "me" });
  assert.equal(v.buttons[0].disabled, false);
  assert.equal(v.line, "원격조종 실행 중 · 조사 room");
  const d = hubView(st({ teleop_variant: { kind: "drive" } }), { clientId: "me" });
  assert.equal(d.line, "원격조종 실행 중 · 지도에서 이동");
  // a restart after an exit keeps the variant (Codex E r1 P2-6)
  const ended = hubView(st({ teleop_variant: { kind: "drive" }, child: null,
                             last_exit: { mode: "teleop", code: 1, tail: ["x"] } }), { clientId: "me" });
  assert.deepEqual(ended.action.teleop, { kind: "drive" });
});

test("[조사 모드] with 자동 탐사: the hub is asked for the explorer too, and the bar says it", () => {
  assert.deepEqual(surveyVariant(" room ", false), { kind: "survey", name: "room" });
  const auto = surveyVariant("room", true);
  assert.deepEqual(auto, { kind: "survey", name: "room", explore: true });
  assert.equal(hubView(st({ teleop_variant: auto }), { clientId: "me" }).line, "원격조종 실행 중 · 조사 room (자동 탐사)");
});

test("the requests carry the variant and the folder", () => {
  assert.deepEqual(hubRequest("mode", st(), { to: "teleop", teleop: { kind: "survey", name: "room" }, clientId: "me" }),
                   { t: "mode", epoch: 3, client_id: "me", request_id: null, to: "teleop",
                     teleop: { kind: "survey", name: "room" } });
  assert.deepEqual(hubRequest("survey_build", st(), { folder: "room_s1", clientId: "me", leaseId: "L" }),
                   { t: "survey_build", epoch: 3, client_id: "me", request_id: null, folder: "room_s1", lease_id: "L" });
  assert.deepEqual(hubRequest("drive_map", st(), { clientId: "me", build: { folder: "room_s1", build: 1, report_sha256: "ab" } }),
                   { t: "drive_map", epoch: 3, client_id: "me", request_id: null, folder: "room_s1", build: 1,
                     report_sha256: "ab" });
  assert.match(hubReplyText({ ok: false, why: "survey_not_ended" }), /조사 끝/);
  assert.match(hubReplyText({ ok: false, why: "building" }), /지도 만드는 중/);
  assert.match(hubReplyText({ ok: false, why: "drive_map_refused:report_changed" }), /이동 지도/);
});

test("a survey cut by a stuck console: its map up to there is offered, though the next survey console runs", () => {
  const cut = { mode: "teleop", stopped_at: 1, at: 2, survey_lost: true, folder: "room_s1" };
  const s = st({ teleop_variant: { kind: "survey", name: "room" }, stuck_restart: cut }, {});
  const f = surveyFlow(s, { clientId: "me" });
  assert.match(f.build.line, /중간에 끊김 \(room_s1\)/);
  assert.deepEqual([f.build.again.folder, f.build.again.disabled], ["room_s1", false]);
  assert.match(hubView(s, { clientId: "me" }).why.text, /달린 데까지로 지도를/);
  assert.equal(surveyFlow(st({ stuck_restart: { ...cut, folder: null } }, {}), { clientId: "me" }).build, null);
});

test("the survey card offers [지도 만들기] on an ended record, also one with rows missing, only through the hub", () => {
  const ended = { state: "ended", folder: "room_s1", mark_ids: ["M1"], marked: ["M1"], record: { complete: true } };
  const withHub = surveyCard(ended, { hasLease: true, hubBuild: true });
  assert.deepEqual(withHub.buttons, [{ kind: "hub_build", label: "지도 만들기", enabled: true }]);
  assert.match(withHub.result.text, /지도 만들기/);
  assert.deepEqual(surveyCard(ended, { hasLease: true }).buttons, []);
  const torn = surveyCard({ ...ended, record: { complete: false } }, { hasLease: true, hubBuild: true });
  assert.deepEqual(torn.buttons, withHub.buttons);
  assert.match(torn.result.text, /빠진 데가/);
  assert.deepEqual(surveyRequest({ survey: "hub_build", folder: "room_s1" }),
                   { kind: "survey_build", hub: true, fields: { folder: "room_s1" } });
});

test("a restart after the restart limit keeps the variant too (Codex E r2 P2-9)", () => {
  const v = hubView(st({ teleop_variant: { kind: "drive" }, child: null,
                         failed: { step: "restart_limit", mode: "teleop", code: 1, tail: [] } }), { clientId: "me" });
  assert.deepEqual(v.action.teleop, { kind: "drive" });
});

test("a button keeps its own ink in a coloured banner (the 2026-12-22 map card: dark on dark)", () => {
  const css = readFileSync(new URL("../app.css", import.meta.url), "utf8");
  assert.match(css, /^\.btn \{[^}]*background: var\(--panel-2\); color: var\(--fg\);/m);
  assert.match(css, /^\.why-banner \.hint \{ color: inherit;/m);
});
