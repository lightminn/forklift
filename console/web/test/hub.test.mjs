import { test } from "node:test";
import assert from "node:assert/strict";
import { hubReplyText, hubRequest, hubView } from "../js/hub.js";

const BASE = { t: "hub_status", mode: "teleop", default_mode: "teleop", epoch: 3, modes: ["teleop", "bench"],
               previous_mode: null, child: { mode: "teleop", pid: 10, port: 8770, since: null, listening: true, stopping: false },
               switching: null, failed: null, last_exit: null, last_stop: null, lease_holder: null };
const st = (over = {}) => ({ ...BASE, ...over });

test("not the hub's status draws nothing", () => {
  assert.equal(hubView(null), null);
  assert.equal(hubView({ t: "state" }), null);
});

test("running: the configured modes and off, the current one pressed, one press each", () => {
  const v = hubView(st(), { clientId: "me" });
  assert.deepEqual(v.buttons.map((b) => [b.mode, b.label, b.pressed, b.disabled]),
                   [["teleop", "원격조종", true, false], ["bench", "벤치", false, false], ["off", "끔", false, false]]);
  assert.equal(v.line, "원격조종 실행 중");
  assert.match(v.hint, /DISARM/);
  assert.equal(v.why, null);
  assert.equal(v.action, null);
});

test("another page's lease or a switch under way disables every button", () => {
  assert.ok(hubView(st({ lease_holder: "other" }), { clientId: "me" }).buttons.every((b) => b.disabled));
  assert.ok(hubView(st({ lease_holder: "me" }), { clientId: "me" }).buttons.every((b) => !b.disabled));
  const v = hubView(st({ switching: { from: "teleop", to: "bench", step: "stopping", why: "request" } }), { clientId: "me" });
  assert.ok(v.buttons.every((b) => b.disabled));
  assert.equal(v.line, "모드 바꾸는 중 · 원격조종 닫는 중(정지 확인) → 벤치 켜는 중");
});

test("a failed switch goes to the top row with its step, exit, holder and last line, and offers the revert", () => {
  const v = hubView(st({ child: null, mode: "bench", previous_mode: "teleop",
                         failed: { step: "lock", mode: "bench", holder: { pid: 77, tool: "bringup.py" },
                                   reason: "보드를 다른 프로세스가 잡고 있음: pid 77 (bringup.py)" } }));
  assert.equal(v.why.tone, "bad");
  assert.match(v.why.text, /^모드 전환 실패 \(보드 해제 대기\): 보드를 다른 프로세스가 잡고 있음/);
  assert.match(v.why.text, /보드 보유: pid 77 \(bringup.py\)/);
  assert.deepEqual([v.action.kind, v.action.label], ["revert", "이전 모드로 되돌리기 (원격조종)"]);
  const s = hubView(st({ child: null, failed: { step: "start", mode: "teleop", code: 2, tail: ["usage: …", "error: --x"],
                                               reason: "teleop 콘솔이 켜지기 전에 종료됨 (exit 2): error: --x" } }));
  assert.equal(s.why.text, "모드 전환 실패 (새 모드 시작): teleop 콘솔이 켜지기 전에 종료됨 (exit 2): error: --x");
  assert.equal(s.action, null); // no previous mode to go back to
  const r = hubView(st({ child: null, failed: { step: "restart_limit", mode: "bench", code: 1, tail: ["boom"], reason: "10 restarts in 120 s" } }));
  assert.deepEqual([r.action.kind, r.action.to, r.action.label], ["mode", "bench", "다시 켜기 (벤치)"]);
});

test("a console that ended by itself is the top row with its exit and last line, and a restart", () => {
  const v = hubView(st({ mode: "bench", child: null, last_exit: { mode: "bench", code: 2, tail: ["a", "port busy"] } }));
  assert.equal(v.why.text, "벤치 콘솔이 종료됨 (exit 2): port busy");
  assert.deepEqual([v.action.kind, v.action.to, v.action.label], ["mode", "bench", "다시 켜기"]);
  assert.equal(v.line, "벤치 꺼져 있음");
  // the exit of a mode left since then is not shown
  assert.equal(hubView(st({ last_exit: { mode: "bench", code: 2, tail: [] } })).why, null);
});

test("an unconfirmed stop is a waiting top row; a confirmed one is nothing", () => {
  const v = hubView(st({ last_stop: { mode: "bench", confirmed: false, warning: "이전 모드의 정지 확인 없음: no closing verdict" } }));
  assert.equal(v.why.tone, "wait");
  assert.match(v.why.text, /^이전 모드의 정지 확인 없음: no closing verdict/);
  assert.equal(hubView(st({ last_stop: { mode: "bench", confirmed: true } })).why, null);
});

test("off and starting lines", () => {
  assert.equal(hubView(st({ mode: "off", child: null })).line, "콘솔 꺼짐");
  assert.equal(hubView(st({ child: { ...BASE.child, listening: false } })).line, "원격조종 켜는 중");
  assert.equal(hubView(st({ switching: { from: "bench", to: null, step: "reaping", why: "exited" } })).line,
               "벤치 콘솔이 종료됨 · 남은 프로세스 정리 중");
});

test("a request carries the hub epoch, the client id and the lease id only when held", () => {
  assert.deepEqual(hubRequest("mode", st(), { to: "bench", clientId: "me", leaseId: "L1", requestId: "r1" }),
                   { t: "mode", to: "bench", epoch: 3, client_id: "me", request_id: "r1", lease_id: "L1" });
  assert.deepEqual(hubRequest("revert", st(), { clientId: "me", leaseId: null, requestId: "r2" }),
                   { t: "revert", epoch: 3, client_id: "me", request_id: "r2" });
});

test("refusals in words", () => {
  assert.equal(hubReplyText({ ok: true, why: null }), null);
  assert.equal(hubReplyText({ ok: false, why: "lease_held_by_another" }), "다른 화면이 조종 권한을 가짐");
  assert.equal(hubReplyText({ ok: false, why: "stale_epoch" }), "허브 상태가 바뀜 · 다시 누르세요");
  assert.equal(hubReplyText({ ok: false, why: "mode_not_configured:operating" }), "운용 모드는 아직 설정되지 않음");
  assert.equal(hubReplyText({ ok: false, why: "lock" }), null); // the top row has it
  assert.equal(hubReplyText({ ok: false, why: "odd" }), "odd");
});
