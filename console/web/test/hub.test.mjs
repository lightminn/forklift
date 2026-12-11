import { test } from "node:test";
import assert from "node:assert/strict";
import { handoverText, hubReplyText, hubRequest, hubView } from "../js/hub.js";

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
                   [["teleop", "원격조종", true, true], ["bench", "벤치", false, false], ["off", "끔", false, false]]);
  assert.equal(v.buttons[0].title, "실행 중"); // pressing the running mode would restart its console (Codex PR-2 r1 P2-1)
  assert.equal(v.line, "원격조종 실행 중");
  assert.match(v.hint, /DISARM/);
  assert.equal(v.why, null);
  assert.equal(v.action, null);
});

test("another page's lease or a switch under way disables every button", () => {
  assert.ok(hubView(st({ lease_holder: "other" }), { clientId: "me" }).buttons.every((b) => b.disabled));
  assert.ok(hubView(st({ lease_holder: "me" }), { clientId: "me" }).buttons.slice(1).every((b) => !b.disabled));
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

test("until the reopened socket sends its first status every control is held (Codex PR-2 r1 P2-3)", () => {
  const v = hubView(st({ child: null, previous_mode: "bench", failed: { step: "lock", mode: "teleop", reason: "x" } }),
                    { clientId: "me", live: false });
  assert.ok(v.buttons.every((b) => b.disabled && b.title === "허브에 다시 연결하는 중"));
  assert.equal(v.action.disabled, true);
});

test("a failed or ended running mode can be restarted from its button again", () => {
  const ended = hubView(st({ child: null, last_exit: { mode: "teleop", code: 1, tail: [] } }), { clientId: "me" });
  assert.equal(ended.buttons[0].disabled, false);
  const failed = hubView(st({ failed: { step: "start", mode: "teleop", reason: "x" } }), { clientId: "me" });
  assert.equal(failed.buttons[0].disabled, false);
  assert.equal(hubView(st({ mode: "off", child: null }), { clientId: "me" }).buttons[2].disabled, true);
});

test("a failure keeps the unconfirmed stop beside it, and a late console's own exit (Codex PR-2 r1 P2-2)", () => {
  const v = hubView(st({ mode: "bench", child: null, previous_mode: "teleop",
                         last_stop: { mode: "teleop", confirmed: false, warning: "이전 모드의 정지 확인 없음: no closing verdict" },
                         failed: { step: "port", mode: "bench", reason: "백엔드 포트 8770 을 다른 프로세스가 잡고 있음" } }));
  assert.match(v.why.text, /백엔드 포트 .* · 이전 모드의 정지 확인 없음: no closing verdict$/);
  assert.equal(v.action.kind, "revert");
  const late = hubView(st({ mode: "bench", child: null, previous_mode: null,
                            failed: { step: "start", mode: "bench", pid: 41, tail: [], reason: "bench 콘솔이 60 s 안에 열리지 않음" },
                            last_exit: { mode: "bench", pid: 41, code: 4, tail: ["gave up"] } }));
  assert.match(late.why.text, /이후 종료 \(exit 4\): gave up/);
  assert.deepEqual([late.action.kind, late.action.to], ["mode", "bench"]);
  // an older run's exit is not this failure's (Codex PR-2 r2 P2-4)
  const old = hubView(st({ mode: "bench", child: null, previous_mode: null,
                           failed: { step: "start", mode: "bench", reason: "시작 못 함: runner missing" },
                           last_exit: { mode: "bench", pid: 12, code: 23, tail: ["old run board error"] } }));
  assert.equal(old.why.text, "모드 전환 실패 (새 모드 시작): 시작 못 함: runner missing");
  assert.equal(hubView(st({ switching: { from: "teleop", to: "off", step: "stopping", why: "request" } })).line,
               "모드 바꾸는 중 · 원격조종 닫는 중(정지 확인) → 콘솔 끄는 중");
});

test("the hand-over gate: what it waits for, and what it opened on (Codex PR-2 r1 P2-6)", () => {
  assert.equal(handoverText(null), null);
  assert.deepEqual(handoverText({ opened: false, reason: "handover:standing", stand_s: 0.2, need_s: 0.5 }),
                   { tone: "wait", text: "이전 모드 정지 확인 대기 — 바퀴 정지 확인 중 · 0.2/0.5 s" });
  assert.deepEqual(handoverText({ opened: true, evidence: { kind: "wheels_still", stand_s: 0.52 } }),
                   { tone: "ok", text: "정지 확인 근거: 두 바퀴 정지 0.5 s" });
  const off = handoverText({ opened: true, evidence: { kind: "outputs_off_only", stand_s: 3.01 } });
  assert.equal(off.tone, "wait");
  assert.match(off.text, /출력 꺼짐만 확인\(차 정지는 재지 않음\) 3.0 s$/);
});

test("an operating refusal and end read in their own words, not the JSON's last line (PR-3)", () => {
  const refused = hubView(st({ mode: "operating", child: null, previous_mode: "teleop",
                               failed: { step: "start", mode: "operating", code: 2, tail: ["  ]", "}"],
                                         why: ["current_site_stale:s10a", "device_busy:77"],
                                         reason: "operating 시작 거부: current_site_stale:s10a · device_busy:77" } }));
  assert.equal(refused.why.text, "모드 전환 실패 (새 모드 시작): operating 시작 거부: current_site_stale:s10a · device_busy:77");
  assert.equal(refused.action.kind, "revert");
  const done = hubView(st({ mode: "operating", child: null,
                            last_exit: { mode: "operating", pid: 9, code: 0, tail: ["}"], why: ["mission_done"],
                                         verdict: { t: "hub_close", stop: "confirmed" } } }));
  assert.deepEqual([done.why.tone, done.why.text], ["wait", "운용 콘솔이 끝남 (exit 0): mission_done"]);
  assert.deepEqual([done.action.kind, done.action.to], ["mode", "operating"]);
  const fault = hubView(st({ mode: "operating", child: null,
                             last_exit: { mode: "operating", pid: 9, code: 1, tail: ["}"], why: ["real_startup_slow:slam_launch"] } }));
  assert.deepEqual([fault.why.tone, fault.why.text],
                   ["bad", "운용 콘솔이 종료됨 (exit 1): real_startup_slow:slam_launch · 종료 판정 없음"]);
  // exit 0 without a closing verdict is not shown as finished (Codex PR-3 r2 new P2)
  const lost = hubView(st({ mode: "operating", child: null,
                            last_exit: { mode: "operating", pid: 9, code: 0, why: ["mission_done"], verdict: null } }));
  assert.deepEqual([lost.why.tone, lost.why.text], ["bad", "운용 콘솔이 종료됨 (exit 0): mission_done · 종료 판정 없음"]);
  // a finished mission whose closing DISARM was not confirmed says so beside its end (Codex PR-3 r1 P2-6)
  const held = hubView(st({ mode: "operating", child: null,
                            last_exit: { mode: "operating", pid: 9, code: 1, why: ["mission_done"],
                                         verdict: { t: "hub_close", stop: "unconfirmed", reason: "disarm_unconfirmed" } } }));
  assert.deepEqual([held.why.tone, held.why.text],
                   ["bad", "운용 콘솔이 종료됨 (exit 1): mission_done · 정지 확인 없음: disarm_unconfirmed"]);
});
