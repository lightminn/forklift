import { test } from "node:test";
import assert from "node:assert/strict";
import { createSession } from "../js/protocol.js";
import { BENCH_TEXT } from "../js/profile.js";
import { CLEAR_CAUSE_DEFAULT, RUN_DEFAULTS, runNote, shouldTakeLease, startBlocked } from "../js/bench.js";
import { HIGH_DUTY_DISTANCE, clearedOnChange, rangeMarkBefore, runKind, restWords, targetsInWindow, Graph, advice, bypassChips, clearView, createBenchController, fieldState, isBenchWelcome,
  resultView, runFields, wheelDelta, adviceKey, wheelTurns, MT_HOLD_TARGETS, DEFAULT_SOURCE, BYPASS, HOST_BYPASS,
  bypassClearedOnChange } from "../js/bench.js";

// docs/plans/2026-11-27-bench-console.md 4 and 4.1: the bench screen's model on the real console session

const BENCH = { t: "welcome", api: "console/1", session_epoch: 9, session: "bench", backend: "real",
  product: "forklift-mcu commission OPEN v0 rec=0 lim=lr1 bench6", capabilities: { control: true, bench: true },
  request_token: 77 };
const REAL = { t: "welcome", api: "console/1", session_epoch: 9, backend: "real", capabilities: { control: true },
  request_token: 78 };
const ISAAC = { t: "welcome", api: "console/1", session_epoch: 11, backend: "isaac", capabilities: { control: true } };
const HIL = { t: "welcome", api: "console/1", session_epoch: 12, backend: "real", capabilities: { control: true },
  request_token: 79 };

function rig() {
  const sent = [];
  let t = 0, n = 0;
  const s = createSession({ clientId: "tab", send: (m) => sent.push(m), now: () => t, newId: () => `id${++n}` });
  const b = createBenchController({ session: s, now: () => t });
  s.subscribe((msg) => b.onMessage(msg));
  const welcome = (w) => { s.onMessage(w); b.onWelcome(w); };
  const disconnect = () => { s.onDisconnect(); b.onDisconnect(); };
  return { s, b, sent, welcome, disconnect, tick: (dt) => { t += dt; } };
}

const FORM = { axis: "L", duty: "0.1", seconds: "0.6", power_switch_in_hand: true };

test("only a bench welcome shows the bench screen", () => {
  assert.equal(isBenchWelcome(BENCH), true);
  for (const w of [REAL, ISAAC, HIL, null, {}]) assert.equal(isBenchWelcome(w), false);
});

test("welcome before -> bench -> disconnect -> REAL / Isaac / HIL: the screen and its requests follow (plan 4 (a))", () => {
  const { b, sent, welcome, disconnect } = rig();
  assert.equal(b.visible, false);
  assert.equal(b.run(FORM).sent, null); // before any welcome nothing is sent
  welcome(BENCH);
  assert.equal(b.visible, true);
  disconnect();
  assert.equal(b.visible, false);
  for (const w of [REAL, ISAAC, HIL]) {
    const before = sent.length;
    welcome(w);
    assert.equal(b.visible, false);
    assert.equal(b.run(FORM).sent, null);
    assert.equal(b.disarm(), null);
    assert.equal(b.clearFaults("x").sent, null);
    assert.ok(!sent.slice(before).some((m) => String(m.t).startsWith("bench_") || m.t === "clear_faults"));
    disconnect();
  }
});

test("a bench request lost with its connection is never resent; the shared STOP is (plan 4 (a''))", () => {
  for (const next of [BENCH, { ...BENCH, session_epoch: 10, request_token: 90 }]) {
    const { s, b, sent, welcome, disconnect, tick } = rig();
    welcome(BENCH);
    s.onMessage({ t: "ack", request_id: s.request("lease_request") && sent.at(-1).request_id, lease_id: "L1" });
    const id = b.run(FORM).sent;
    assert.ok(id && sent.at(-1).t === "bench_run" && sent.at(-1).request_id === id);
    const clr = b.clearFaults("cause").sent;
    s.stop("console");
    const stopId = sent.at(-1).request_id;
    disconnect(); // no ACK came for any of them
    assert.deepEqual(b.pending, []);
    welcome(next);
    tick(5000);
    s.pump();
    const after = sent.filter((m) => m.request_id === id || m.request_id === clr);
    assert.equal(after.length, 2); // the first sends only: not one resend after the disconnect
    assert.ok(sent.filter((m) => m.request_id === stopId).length >= 2); // STOP keeps being sent until answered
  }
});

test("an answer to a forgotten bench request is not this connection's reply", async () => {
  const { s, b, sent, welcome, disconnect } = rig();
  welcome(BENCH);
  const id = b.run(FORM).sent;
  disconnect();
  welcome(BENCH);
  s.onMessage({ t: "ack", of: "bench_run", request_id: id });
  await new Promise((r) => setImmediate(r));
  assert.deepEqual(b.replies, []);
  assert.ok(sent.length > 0);
});

test("replies are kept with their reason and detail", async () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  const id = b.run(FORM).sent;
  s.onMessage({ t: "reject", of: "bench_run", request_id: id, reason: "bench_refused",
    detail: "duty must be within +-0.5 (the bench run's limit)" });
  await new Promise((r) => setImmediate(r));
  const r = b.replies.at(-1);
  assert.equal(r.reason, "bench_refused");
  assert.equal(r.detail, "duty must be within +-0.5 (the bench run's limit)");
});

test("fields that do not fit the axis or the source are closed; hold and stop open on the measured source only", () => {
  const l = fieldState({ axis: "L" });
  assert.deepEqual(l.sources, ["mt", "none"]); // A1c-3: a wheel's measured source is MT, its default
  assert.equal(l.source, "mt");
  assert.equal(l.windowOpen, false);
  assert.equal(l.bypassOpen.steer_range, false);
  const m = fieldState({ axis: "M" });
  assert.deepEqual(m.sources, ["kth", "none"]);
  assert.equal(m.source, "kth");
  assert.equal(m.windowOpen, false); // user 2026-11-30: the range check is off by default, so no window
  assert.equal(m.rangeOff, true);
  assert.equal(m.bypassOpen.steer_range, true);
  assert.equal(m.bypassOpen.lift_range, false);
  const on = fieldState({ axis: "M", checks_on: ["steer_range"] }); // kept on under 고급: the window opens
  assert.equal(on.windowOpen, true);
  assert.equal(on.rangeOff, false);
  assert.equal(l.holdOpen, true);
  assert.equal(l.stopOpen, true);
  assert.equal(l.mt, true);
  assert.equal(m.holdOpen, true);
  assert.equal(m.stopOpen, true);
  assert.equal(m.mt, false);
  for (const none of [fieldState({ axis: "M", source: "none" }), fieldState({ axis: "R", source: "none" })]) {
    assert.equal(none.holdOpen, false);
    assert.equal(none.stopOpen, false);
  }
  // a source the axis does not measure falls back to its own (never KTH on a wheel, never MT on steering)
  assert.equal(fieldState({ axis: "L", source: "kth" }).source, "mt");
  assert.equal(fieldState({ axis: "M", source: "mt" }).source, "kth");
  for (const f of [l, m]) assert.equal(f.kthInvalid, false); // a measured run never carries it
  assert.equal(fieldState({ axis: "M", source: "none" }).kthInvalid, true); // the back end's own for source none
  assert.equal(fieldState({ axis: "M", source: "none", checks_on: ["kth_invalid"] }).kthInvalid, false);
});

test("the run's fields: no confirmation flags, no limit fields, checks kept on only under 고급 (user 2026-11-30)", () => {
  const { fields, problems } = runFields({ axis: "M", duty: "0.12", seconds: "1", window_lo: "-0.2", window_hi: "0.2",
    power_switch_in_hand: true, large_confirm: "x", checks_on: ["steer_range", "lift_range"],
    physical_setup: "decoupled", bench_duty_max: "0.5", bench_time_max: "9" });
  assert.deepEqual(problems, []);
  assert.deepEqual(fields.window, [-0.2, 0.2]); // the range kept on: its window goes out
  assert.deepEqual(fields.checks_on, ["steer_range"]); // lift_range does not apply to steering
  for (const k of ["power_switch_in_hand", "wheels_lifted", "vcc_watched", "large_confirm", "bypass", "bench_duty_max",
    "bench_time_max"]) {
    assert.equal(k in fields, false, k); // never sent: the back end fills the limits, the bypasses are its defaults
  }
  assert.equal(fields.physical_setup, "decoupled");
  const off = runFields({ axis: "M", duty: "0.2", seconds: "1", window_lo: "-0.2", window_hi: "0.2" });
  assert.equal(off.fields.window, undefined); // the range off by default: no window
  assert.deepEqual(off.fields.checks_on, []);
  assert.deepEqual(off.problems, []);
  assert.deepEqual(runFields({ axis: "M", duty: "x", seconds: "", window_lo: "a", checks_on: ["steer_range"] }).problems,
    ["duty", "window"]); // an empty time takes RUN_DEFAULTS; a typo stays a problem
  const empty = runFields({ axis: "M", duty: "", seconds: "" });
  assert.deepEqual(empty.problems, []);
  assert.equal(empty.fields.duty, 0.1);
  assert.equal(empty.fields.seconds, 1);
});

test("the advice is shown, never a refusal (plan 0.2)", () => {
  assert.deepEqual(advice({ axis: "M", bypass: ["steer_range"] }), ["rangeOff"]);
  assert.deepEqual(advice({ axis: "L" }), []);
  const { problems } = runFields({ axis: "M", duty: "0.2", seconds: "1", bypass: ["steer_range"] });
  assert.deepEqual(problems, []); // a bypass without the decoupling still sends
});

test("the chips keep what the MCU confirmed apart from the host's", () => {
  const c = bypassChips({ bench: { mcu_bypass: ["steer_range"] },
    run: { bypass_asked: ["steer_range"], bypass_host: [] } });
  assert.deepEqual(c, { mcu: ["steer_range"], host: [], asked: ["steer_range"] });
  assert.deepEqual(bypassChips(null), { mcu: [], host: [], asked: [] });
});

test("the result view reads verdict one and leaves two and three to B2", () => {
  const v = resultView({ verdict: { run_cleanup: { ok: false, why: ["aborted:stop"] } }, closed: "ended",
    stop_reason: "end_zero", aborted: "stop", peak_current_ma: [120, 0, 0, 0], record: "/r/x", axis: "L" });
  assert.equal(v.ok, false);
  assert.deepEqual(v.why, ["aborted:stop"]);
  assert.equal(v.stopReason, "end_zero");
  assert.deepEqual(v.peakCurrentMa, [120, 0, 0, 0]);
  assert.equal(v.holdVerdict, null);
  assert.equal(resultView(null), null);
});

test("the stream fills the 10 s graph and only on the bench screen of this epoch", () => {
  const { s, b, welcome, tick } = rig();
  const st = (gen) => ({ t: "bench_state", session_epoch: 9, control_gen: gen, mode: "PAUSED", stops: 0,
    lease: null, board: { duty_e4: [1000, 0, 0, 0], current_ma: [50, 0, 0, 0], steering_rad: null, lift_m: 0.1,
      wheel_count: [100, 0] } });
  s.onMessage(st(1));
  assert.equal(b.graph.samples.length, 0); // not shown yet
  welcome(BENCH);
  for (let k = 0; k < 30; k += 1) {
    s.onMessage({ ...st(1), board: { ...st(1).board, wheel_count: [100 + k, 0] } });
    tick(500);
  }
  assert.ok(b.graph.samples.length <= 21); // 10 s at 2 Hz plus the edge
  const ser = b.graph.series("L");
  assert.equal(ser[0].value, 0);
  assert.equal(ser.at(-1).duty, 0.1);
  s.onMessage({ ...st(1), session_epoch: 8 });
  assert.notEqual(b.state.session_epoch, 8);
});

test("the graph keeps only the last window", () => {
  const g = new Graph(1000);
  for (let t = 0; t <= 3000; t += 100) g.push(t, { board: { duty_e4: [0, 0, 0, 0], current_ma: [0, 0, 0, 0],
    wheel_count: [t, 0] } });
  assert.ok(g.samples[0].t >= 2000);
});

test("bench_state carries the control generation and the lease holder into the session (plan 4.1)", async () => {
  const { s, sent, welcome } = rig();
  welcome(BENCH);
  const p = s.request("lease_request");
  s.onMessage({ t: "ack", of: "lease_request", request_id: sent.at(-1).request_id, lease_id: "L1", control_gen: 3 });
  await p;
  s.onMessage({ t: "bench_state", session_epoch: 9, control_gen: 4, lease: { client_id: "tab", remaining_s: 3 } });
  assert.equal(s.hasLease, true);
  assert.equal(s.generations.control_gen, 4);
  s.request("bench_run", { axis: "L" });
  assert.equal(sent.at(-1).control_gen, 4); // the first bench request carries the current generation
  s.onMessage({ t: "bench_state", session_epoch: 8, control_gen: 99, lease: null }); // another session: not taken
  assert.equal(s.generations.control_gen, 4);
  s.onMessage({ t: "bench_state", session_epoch: 9, control_gen: 5, lease: { client_id: "other" } });
  assert.equal(s.hasLease, false);
  assert.equal(s.benchState.control_gen, 5);
});

test("a non-bench session never has a bench state", () => {
  const { s, welcome } = rig();
  welcome(REAL);
  s.onMessage({ t: "state", session_epoch: 9, control_gen: 2, arm_gen: 0, armed: false, mode: "PAUSED" });
  assert.equal(s.benchState, null);
});

test("after a disconnect, a pump before the next welcome resends no bench request, only the STOP (round 2 P2-6)", () => {
  for (const next of [BENCH, { ...BENCH, session_epoch: 10, request_token: 90 }]) {
    const { s, b, sent, welcome, disconnect, tick } = rig();
    welcome(BENCH);
    s.onMessage({ t: "state", session_epoch: 9, control_gen: 1, arm_gen: 0, armed: false, mode: "PAUSED" });
    s.onMessage({ t: "bench_state", session_epoch: 9, control_gen: 1, lease: null, board: { mode: "FAULT" } });
    const run = b.run(FORM).sent;
    const clr = b.clearFaults("cause").sent;
    s.stop("console");
    const stopId = sent.at(-1).request_id;
    disconnect();
    const before = sent.length;
    tick(2000);
    s.pump(); // the new socket is open, its welcome not here yet
    const resent = sent.slice(before);
    assert.ok(!resent.some((m) => m.request_id === run || m.request_id === clr));
    assert.ok(resent.some((m) => m.request_id === stopId));
    welcome(next);
    tick(2000);
    s.pump();
    assert.ok(!sent.slice(before).some((m) => m.request_id === run || m.request_id === clr));
  }
});

test("one start at a time: a second press while the first waits is not sent (round 2 P2-2)", () => {
  const { b, sent, welcome } = rig();
  welcome(BENCH);
  const first = b.run(FORM);
  const second = b.run(FORM);
  assert.ok(first.sent);
  assert.equal(second.sent, null);
  assert.deepEqual(second.problems, ["busy"]);
  assert.equal(sent.filter((m) => m.t === "bench_run").length, 1);
});

test("a late ACK of a resend never clears the result that already came (round 2 P2-2)", async () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  const id = b.run(FORM).sent;
  s.onMessage({ t: "bench_result", request_id: id, closed: "ended", verdict: { run_cleanup: { ok: true, why: [] } } });
  assert.equal(b.result.request_id, id);
  s.onMessage({ t: "ack", of: "bench_run", request_id: id });
  await new Promise((r) => setImmediate(r));
  assert.equal(b.result?.request_id, id);
});

test("another tab's result is the previous one, never this tab's", () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  b.run(FORM);
  s.onMessage({ t: "bench_result", request_id: "someone-else", closed: "ended" });
  assert.equal(b.result, null);
  assert.equal(b.previous.request_id, "someone-else");
});

test("the clear's end is this tab's clear_result only, with its before and after (round 2 P2-1)", () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  s.onMessage({ t: "bench_state", session_epoch: 9, control_gen: 1, lease: null, board: { mode: "FAULT" } });
  const id = b.clearFaults("over-current on M").sent;
  s.onMessage({ t: "clear_result", request_id: "other", result: "cleared" });
  assert.equal(b.clear, null);
  s.onMessage({ t: "clear_result", request_id: id, result: "not_cleared", why: "reject DRIVER",
    before: { mode: "FAULT", fault_flags: ["OVERCURRENT_M"], driver_status: ["C0", "C0", "E2", "C0"] },
    after: { mode: "FAULT", fault_flags: ["OVERCURRENT_M"], driver_status: ["C0", "C0", "E2", "C0"] } });
  const v = clearView(b.clear);
  assert.equal(v.ok, false);
  assert.equal(v.result, "not_cleared");
  assert.equal(v.before.faults, "OVERCURRENT_M");
  assert.equal(v.after.driver, "C0 C0 E2 C0");
});

test("the answers of an earlier connection are not shown on the next one (P3)", async () => {
  const { s, b, welcome, disconnect } = rig();
  welcome(BENCH);
  const id = b.run(FORM).sent;
  s.onMessage({ t: "reject", of: "bench_run", request_id: id, reason: "bench_refused", detail: "x" });
  await new Promise((r) => setImmediate(r));
  assert.equal(b.replies.length, 1);
  disconnect();
  welcome({ ...BENCH, session_epoch: 10 });
  assert.deepEqual(b.replies, []);
});

test("the count graph follows the firmware's 32-bit step and breaks at a boot change (round 2 P2-4)", () => {
  assert.equal(wheelDelta(0, 2 ** 32 - 1), 1);
  assert.equal(wheelDelta(2 ** 32 - 1, 0), -1);
  assert.equal(wheelDelta(105, 100), 5);
  const g = new Graph(100000);
  const push = (t, boot, c) => g.push(t, { board: { boot_id: boot, duty_e4: [0, 0, 0, 0], current_ma: [0, 0, 0, 0],
    wheel_count: [c, 0] } });
  push(0, 1, 2 ** 32 - 2);
  push(10, 1, 2 ** 32 - 1);
  push(20, 1, 0); // the 32-bit wrap: +1, not a fall
  push(30, 2, 0); // a reboot: the line breaks
  push(40, 2, 5);
  assert.deepEqual(g.series("L").map((p) => p.value), [0, 1, 2, null, 5]);
});

test("a bench session's health reads the bench stream, never 'no state since welcome' (round 2 P2-5)", async () => {
  const { healthRows } = await import("../js/health.js");
  const base = { nowMs: 10000, welcomeAt: 1000, link: { up: true, mediaUp: true }, caps: { control: true },
    state: null, stateAt: null, cameraAt: null, scanAt: null, scanReceivedAt: null, grid: { present: false },
    queue: { run: "idle", items: 0 } };
  const ok = healthRows({ ...base, bench: { stateAt: 9950 } });
  assert.equal(ok.find((r) => r.key === "state").level, "ok");
  assert.equal(ok.find((r) => r.key === "pose").level, "off");
  const silent = healthRows({ ...base, bench: { stateAt: null } });
  assert.equal(silent.find((r) => r.key === "state").level, "crit");
  const vehicle = healthRows({ ...base, bench: null });
  assert.equal(vehicle.find((r) => r.key === "state").level, "crit"); // the vehicle profile as before
});

test("a start stays open after its ACK until its own result: a second press in between is not sent (round 3 P2-1)", async () => {
  const { s, b, sent, welcome } = rig();
  welcome(BENCH);
  const a = b.run(FORM).sent;
  s.onMessage({ t: "ack", of: "bench_run", request_id: a });
  await new Promise((r) => setImmediate(r));
  assert.equal(b.run(FORM).sent, null); // the stream has not shown the run yet, the start is still this tab's
  s.onMessage({ t: "bench_result", request_id: a, closed: "ended" });
  assert.equal(b.result.request_id, a);
  assert.ok(b.run(FORM).sent); // after its result a new start goes
  assert.equal(sent.filter((m) => m.t === "bench_run").length, 2);
});

test("a refused start closes at once", async () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  const a = b.run(FORM).sent;
  s.onMessage({ t: "reject", of: "bench_run", request_id: a, reason: "bench_refused", detail: "x" });
  await new Promise((r) => setImmediate(r));
  assert.equal(b.runPending, false);
  assert.ok(b.run(FORM).sent);
});

test("one clear at a time, its own end shown, an earlier success not left on screen (round 3 P2-2)", () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  const first = b.clearFaults("one").sent;
  s.onMessage({ t: "clear_result", request_id: first, result: "cleared", before: { mode: "FAULT", fault_flags: [] },
    after: { mode: "DISARMED", fault_flags: [] } });
  assert.equal(clearView(b.clear).ok, true);
  const second = b.clearFaults("two").sent;
  assert.equal(b.clear, null); // the earlier success goes with the new attempt
  assert.deepEqual(b.clearFaults("three").problems, ["busy"]); // a press while it runs is not sent
  s.onMessage({ t: "clear_result", request_id: second, result: "refused", why: "the link changed",
    before: { mode: "FAULT", fault_flags: ["OVERCURRENT_M"] }, after: null });
  const v = clearView(b.clear);
  assert.equal(v.ok, false);
  assert.equal(v.after.faults, "확인 불가"); // the board lost: unknown, not none
});

test("the answers are counted past the kept twenty (round 3 P2-3)", async () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  for (let k = 0; k < 25; k += 1) {
    const id = b.disarm();
    s.onMessage({ t: "reject", of: "bench_disarm", request_id: id, reason: "board_not_ready", detail: `n${k}` });
    await new Promise((r) => setImmediate(r));
  }
  assert.equal(b.replies.length, 20);
  assert.equal(b.replySeq, 25);
  assert.equal(b.replies.at(-1).detail, "n24");
});

test("the graph empties by the clock and breaks where the board went away (round 3 P2-4)", () => {
  const g = new Graph(10000);
  const board = (c) => ({ board: { boot_id: 1, duty_e4: [1000, 0, 0, 0], current_ma: [0, 0, 0, 0], wheel_count: [c, 0] } });
  g.push(0, board(0));
  g.push(900, board(10));
  g.push(12000, { board: null }); // the board lost, the socket alive
  assert.ok(g.samples.every((s) => s.t >= 2000)); // the old drive is out of the window
  g.push(12100, board(50));
  g.push(12200, board(60));
  assert.deepEqual(g.series("L").map((p) => p.value), [0, 10]); // nothing older left: no gap to mark
  g.push(12300, { board: null }); // a gap inside the window
  g.push(12400, board(80));
  g.push(12500, board(85));
  assert.deepEqual(g.series("L").map((p) => p.value), [0, 10, null, 0, 5]); // broken, counted again after it
  g.expire(30000);
  assert.equal(g.samples.length, 0);
});

test("main.js wires the bench screen: welcome, disconnect, render and the shared STOP (round 3 P3-4)", async () => {
  const { readFile } = await import("node:fs/promises");
  const src = await readFile(new URL("../js/main.js", import.meta.url), "utf8");
  const welcomeBranch = src.slice(src.indexOf('if (msg.t === "welcome") {'), src.indexOf('} else if (msg.t === "tick")'));
  assert.match(welcomeBranch, /m\.bench\.onWelcome\(msg\);\s*syncBench\(m, benchHooks\(\)\);/);
  const close = src.slice(src.indexOf('ws.addEventListener("close"'), src.indexOf("let media = null"));
  assert.match(close, /m\.bench\.onDisconnect\(\);\s*\/\/[^\n]*\n\s*syncBench\(m, benchHooks\(\)\);/);
  assert.match(src, /m\.session\.subscribe\(\(msg\) => \{\s*m\.bench\.onMessage\(msg\);/);
  assert.match(src, /renderBench\(m, \{ rejectText \}\)/);
  assert.match(src, /const benchHooks = \(\) => \(\{ showView, pressStop, rejectText, requestLease: benchLease \}\);/);
  // the page's own take is dropped from the resend loop after LEASE_ASK_MS (Codex auto-lease r2 P2-1)
  assert.match(src, /m\.session\.forget\(leaseAskId\);/);
  // one ask at a time for the button and the page; forgotten before the protocol's own disconnect (r3 P2-1/P2-2)
  assert.match(src, /if \(leaseAskId !== null\) return Promise\.resolve\(\);/);
  assert.match(close, /forgetLeaseAsk\(\);[^\n]*\n\s*m\.session\.onDisconnect\(\);/);
  assert.match(src, /m\.session\.hasLease \? req\("lease_release"\) : askLease\(\)/);
  assert.match(src, /const LEASE_ASK_MS = 1500;/);
});

test("an earlier run's late ACK never clears the next run's result (round 4 P2-1)", async () => {
  const { s, b, welcome } = rig();
  welcome(BENCH);
  const a = b.run(FORM).sent;
  s.onMessage({ t: "bench_result", request_id: a, closed: "ended" });
  const bId = b.run(FORM).sent;
  s.onMessage({ t: "ack", of: "bench_run", request_id: bId });
  await new Promise((r) => setImmediate(r));
  s.onMessage({ t: "bench_result", request_id: bId, closed: "ended" });
  s.onMessage({ t: "ack", of: "bench_run", request_id: a }); // A's resend answered late
  await new Promise((r) => setImmediate(r));
  assert.equal(b.result?.request_id, bId);
});


// ---- B2 (plan 4.4 decisions 2 and 6) -------------------------------------------------------------------------------
const M = { axis: "M", source: "kth", seconds: 2, power_switch_in_hand: true, bypass: ["steer_range"] };

test("a hold: the target, its gains and the sign the operator gave; the cap may be left out", () => {
  const { fields, problems } = runFields({ ...M, mode: "hold", hold_target: "rel", hold_value: "60", hold_kd: "0.02",
    count_sign: "1" });
  assert.deepEqual(problems, []);
  assert.equal(fields.mode, "hold");
  assert.equal(fields.duty, undefined);
  assert.deepEqual(fields.hold, { target: "rel:60", kd: 0.02 });
  assert.equal(fields.count_sign, 1);
  assert.equal(fields.stop, undefined);
  assert.equal(runKind({ ...M, mode: "hold" }), "hold");
});

test("a hold or a stop without a picked sign goes out with +1 (user 2026-11-30)", () => {
  for (const f of [{ ...M, mode: "hold", hold_target: "here" }, { ...M, duty: "0.2", stop_turns: "0.5" },
    { ...M, duty: "0.2", measure: true }]) {
    const r = runFields(f);
    assert.equal(r.problems.includes("count_sign"), false);
    assert.equal(r.fields.count_sign, 1);
  }
  assert.equal(runFields({ ...M, duty: "0.2", stop_turns: "0.5", count_sign: "-1" }).fields.count_sign, -1);
  assert.deepEqual(runFields({ ...M, duty: "0.2" }).problems, []);  // a plain duty run needs none
});

test("a stop after N turns and a measuring run", () => {
  const d = runFields({ ...M, duty: "0.2", stop_turns: "0.5", count_sign: "-1" });
  assert.deepEqual(d.problems, []);
  assert.deepEqual(d.fields.stop, { turns: 0.5 });
  assert.equal(d.fields.count_sign, -1);
  assert.equal(d.fields.measure, undefined);
  const m = runFields({ ...M, duty: "0.2", measure: true, count_sign: "1" });
  assert.equal(m.fields.measure, true);
  assert.equal(m.fields.stop, undefined);
  // a measuring box left on with a stop typed: the stop wins, the box is not sent
  assert.equal(runKind({ ...M, duty: "0.2", stop_turns: "0.5", measure: true }), "distance");
  assert.ok(runFields({ ...M, duty: "0.2", stop_turns: "-1", count_sign: "1" }).problems.includes("stop_turns"));
});

test("a hold target needs a whole number for abs and rel", () => {
  assert.ok(runFields({ ...M, mode: "hold", hold_target: "abs", hold_value: "12.5", count_sign: "1" })
    .problems.includes("hold_value"));
  assert.ok(runFields({ ...M, mode: "hold", hold_target: "abs", count_sign: "1" }).problems.includes("hold_value"));
  assert.ok(runFields({ ...M, mode: "hold", hold_deadband: "3.5", hold_target: "zero", count_sign: "1" })
    .problems.includes("hold_deadband"));
});

test("the counted fields close on the none source, and a mode change drops the stop", () => {
  assert.equal(runKind({ ...M, source: "none", mode: "hold", stop_turns: "1" }), "duty");
  assert.equal(runKind({ axis: "L", source: "none", mode: "hold" }), "duty");
  // the duty only: every other field keeps its last value (user 2026-11-30)
  for (const c of ["mode", "axis", "source", "kth_invalid"]) assert.deepEqual(clearedOnChange(c), []); // nothing
});

test("a high duty stop is shown, a negative one too, never refused", () => {
  assert.ok(advice({ ...M, duty: "0.45", stop_turns: "0.5" }).includes("highDutyDistance"));
  assert.ok(advice({ ...M, duty: "-0.45", stop_turns: "0.5" }).includes("highDutyDistance"));
  assert.ok(!advice({ ...M, duty: String(HIGH_DUTY_DISTANCE), stop_turns: "0.5" }).includes("highDutyDistance"));
  assert.equal(rangeMarkBefore({ ...M, duty: "0.2", stop_turns: "0.5" }), "unchecked");
  assert.equal(rangeMarkBefore({ ...M, mode: "hold" }), "not_applicable");
  assert.equal(rangeMarkBefore({ ...M, duty: "0.2" }), null);
});

test("the result view carries verdicts 2 and 3 and the B2 labels", () => {
  const v = resultView({ kind: "hold", closed: "ended", stop_reason: "end_zero", start: "accepted", cleanup: "confirmed",
    record_complete: true, verdict: { run_cleanup: { ok: true, why: [], labels: [] } },
    hold: { verdict: { result: "met", end_error: 3, settle: { samples: 100, inside: 97 } }, entries: { label: null },
      settings: { target: "here" } } });
  assert.equal(v.holdVerdict.result, "met");
  assert.equal(v.holdVerdict.endError, 3);
  assert.equal(v.holdVerdict.insideShare, 0.97);
  assert.equal(v.distanceVerdict, null);
  const d = resultView({ kind: "distance", verdict: { run_cleanup: { ok: true, why: [], labels: ["보드 기록만(구동 표본 없음)"] } },
    distance: { result: "reached", stop_counts: 2048, moved_at_cut: 2050 }, rest: { result: "settled_at_100hz", cumulative: 2100 },
    range_mark: "unchecked", late_aborts: ["stop"] });
  assert.equal(d.distanceVerdict.result, "reached");
  assert.deepEqual(d.labels, ["보드 기록만(구동 표본 없음)"]);
  assert.equal(d.rest.cumulative, 2100);
  assert.deepEqual(d.lateAborts, ["stop"]);
  assert.equal(d.rangeMark, "unchecked");
});

test("the graph keeps the run's hold error and breaks on a null", () => {
  const g = new Graph(10000);
  const st = (err) => ({ board: { boot_id: 1, duty_e4: [0, 0, 100, 0], current_ma: [0, 0, 0, 0], steering_rad: 0.1,
    lift_m: 0, wheel_count: [0, 0] }, run: { axis: "M", error_counts: err, deadband: 12 } });
  g.push(0, st(null));
  g.push(10, st(40));
  g.push(20, st(null));  // a pair gap in the middle breaks the line
  g.push(30, st(5));
  const s = g.series("M");
  assert.deepEqual(s.map((x) => x.holdError), [null, 40, null, 5]);
  assert.equal(s[1].deadband, 12);
  assert.equal(g.series("M")[1].target, null);  // no target in these samples
  // another axis's graph never shows the M run's error (B2b r1 P2)
  assert.deepEqual(g.series("H").map((x) => x.holdError), [null, null, null, null]);
});

test("a board gap's sample is null in every field and the legend names each run's target (B2b r3 P2-1, P2-2)", () => {
  const g = new Graph(100000);
  const st = (err, target) => ({ board: { boot_id: 1, duty_e4: [0, 0, 100, 0], current_ma: [0, 0, 0, 0],
    steering_rad: 0.1, lift_m: 0, wheel_count: [0, 0] }, run: { axis: "M", error_counts: err, target, deadband: 12 } });
  g.push(0, st(3, 60));
  g.push(10, { board: null });  // the board lost: no target, no error -- never undefined
  g.push(20, st(2, 60));
  g.push(30, st(null, null));  // the next run, its target not confirmed yet
  g.push(40, st(-8, 120));
  const s = g.series("M");
  assert.deepEqual(s.map((x) => x.target), [60, null, 60, null, 120]);
  assert.deepEqual(s.map((x) => x.holdError), [3, null, 2, null, -8]);
  // every target sample here is alone between a gap or an unconfirmed target: no dashed segment, no legend number
  assert.deepEqual(targetsInWindow(s), []);
  g.push(50, st(-4, 120));
  g.push(60, { board: null });
  g.push(70, st(1, 130));  // alone again: drawn as nothing, named as nothing
  assert.deepEqual(targetsInWindow(g.series("M")), [120]);
  const two = [60, 60, null, 120, 120].map((target) => ({ target }));
  assert.deepEqual(targetsInWindow(two), [60, 120]);  // the earlier run's line keeps its own number
});


test("the hold's cap is its own field: a switch to a duty run never sends it as a fixed output", () => {
  const h = runFields({ ...M, mode: "hold", hold_target: "here", hold_cap: "0.13", duty: "0.4", count_sign: "1" });
  assert.equal(h.fields.duty, 0.13);
  const d = runFields({ ...M, mode: "duty", hold_cap: "0.15" });  // back to a duty run: the cap stays in its field
  assert.equal(d.fields.duty, 0.1); // the duty run's own field, empty: RUN_DEFAULTS, never the cap (user 2026-11-30)
});

test("a number the browser could not read is a typing error, never an empty field", () => {
  assert.ok(runFields({ ...M, duty: "0.2", stop_turns: "NaN", count_sign: "1" }).problems.includes("stop_turns"));
  assert.equal(runKind({ ...M, duty: "0.2", stop_turns: "NaN" }), "distance");  // still a stop run: never a plain one
  assert.ok(runFields({ ...M, mode: "hold", hold_target: "here", hold_kp: "NaN", count_sign: "1" })
    .problems.includes("hold_kp"));
});

test("values below the wire's resolution: the back end's own rounding, for a stop run only", () => {
  assert.ok(runFields({ ...M, duty: "0.2", stop_turns: "0.0001", count_sign: "1" }).problems.includes("stop_turns_too_small"));
  assert.deepEqual(runFields({ ...M, duty: "0.2", stop_turns: "0.0002", count_sign: "1" }).problems, []);
  // exactly half a unit: Python rounds to the even neighbour (0), as the back end does -- refused here too
  assert.ok(runFields({ ...M, duty: "0.2", stop_turns: String(0.5 / 4096), count_sign: "1" })
    .problems.includes("stop_turns_too_small"));
  assert.ok(runFields({ ...M, duty: "0.00005", stop_turns: "0.5", count_sign: "1" }).problems.includes("duty_too_small"));
  // a plain duty run's or a measuring run's small duty is the back end's to judge
  assert.ok(!runFields({ ...M, duty: "0.00001" }).problems.includes("duty_too_small"));
  assert.ok(!runFields({ ...M, duty: "0.00001", measure: true, count_sign: "1" }).problems.includes("duty_too_small"));
});

test("the bundle's setup mark goes with a speed check only, never beside a contradicting setup", () => {
  assert.equal(runFields({ ...M, duty: "0.2", stop_turns: "0.5", count_sign: "1", same_setup: true })
    .fields.same_setup_as_bundle, true);
  assert.equal(runFields({ ...M, duty: "0.2", stop_turns: "0.5", count_sign: "1", same_setup: true,
    physical_setup: "coupled" }).fields.same_setup_as_bundle, undefined);
  assert.equal(runFields({ ...M, mode: "hold", hold_target: "here", count_sign: "1", same_setup: true })
    .fields.same_setup_as_bundle, undefined);
});

test("a hold needs its target picked, and a target change empties the value", () => {
  // none picked holds here (user 2026-11-30: no field to fill); a target this source has no meaning for is refused
  assert.equal(runFields({ ...M, mode: "hold", hold_target: "", count_sign: "1" }).fields.hold.target, "here");
  assert.ok(runFields({ axis: "L", seconds: 1.3, mode: "hold", hold_target: "zero" }).problems.includes("hold_target"));
  assert.deepEqual(clearedOnChange("hold_target"), ["hold_value"]);
  assert.equal(clearedOnChange("axis").includes("hold_cap"), false); // kept (user 2026-11-30)
});

test("the result view: a withheld measure, a missing distance result, the previous hold and the run's bypass", () => {
  const v = resultView({ kind: "measure", measure: { moved: -256, status: "withheld:no_reference" },
    bench_result: { result_bypass: ["steer_range"] }, previous_result: { kind: "hold", stop_reason: "end_zero",
      target: 812, hold_verdict: { result: "undecidable" } }, copy_error: "disk", verdict: { run_cleanup: { ok: true } } });
  assert.equal(v.measure.status, "withheld:no_reference");
  assert.deepEqual(v.resultBypass, ["steer_range"]);
  assert.equal(v.previous.target, 812);
  assert.equal(v.previous.holdVerdict, "undecidable");
  assert.deepEqual(resultView({ previous_result: { kind: "hold", hold_verdict: { result: "undecidable",
    why: ["판정 불가(설정·표본 없음)"] } }, verdict: { run_cleanup: { ok: true } } }).previous.holdWhy,
  ["판정 불가(설정·표본 없음)"]);
  assert.deepEqual(resultView({ rest: { result: "unconfirmed", why: "no_sample" }, verdict: { run_cleanup: { ok: true } } })
    .rest, { result: "unconfirmed", cumulative: null, why: "no_sample", note: null });
  // a reopening during the rest position: the back end sends rest null and the note at the top level (r3 P2-3)
  assert.deepEqual(resultView({ rest: null, rest_note: "reopened", verdict: { run_cleanup: { ok: true } } }).rest,
    { result: null, cumulative: null, why: null, note: "reopened" });
  // the back end's real notes: its cancel reasons (a reopening's is link_reopened; a STOP noted first stays the note)
  assert.equal(resultView({ rest: null, rest_note: "link_reopened", verdict: { run_cleanup: { ok: true } } }).rest.note,
    "link_reopened");
  assert.deepEqual(resultView({ rest: null, rest_note: "stop", verdict: { run_cleanup: { ok: true } } }).rest,
    { result: null, cumulative: null, why: null, note: "stop" });
  // the words: a reopening is always said, the reason noted first after it, raw note keys never shown
  const words = (res) => restWords(resultView({ ...res, verdict: { run_cleanup: { ok: true } } }).rest, BENCH_TEXT);
  assert.equal(words({ rest: null, rest_note: "link_reopened" }), BENCH_TEXT.restLinkEnd.link_reopened);
  // the back end's rest null for a loss or a reboot on the same link: each said by its own name (r5 P2)
  assert.equal(words({ rest: null, rest_note: "link_lost" }), BENCH_TEXT.restLinkEnd.link_lost);
  assert.equal(words({ rest: null, rest_note: "rebooted" }), BENCH_TEXT.restLinkEnd.rebooted);
  // a STOP noted first hides which link change it was: said as a link change, the STOP after it
  assert.equal(words({ rest: null, rest_note: "stop" }),
    `${BENCH_TEXT.restLinkEnd.changed} · ${BENCH_TEXT.restNote.stop}`);
  // the panel's own stop and disarm requests are notes in words too (r5 P3)
  for (const k of ["bench_stop", "bench_disarm"]) {
    assert.ok(!words({ rest: { result: "settled_at_100hz", cumulative: 1 }, rest_note: k }).includes(k));
  }
  assert.ok(!words({ rest: { result: "unconfirmed", why: "no_sample" }, rest_note: "link_lost" }).includes("link_lost"));
  assert.ok(words({ rest: { result: "unconfirmed", why: "no_sample" }, rest_note: "link_lost" })
    .includes(BENCH_TEXT.restNote.link_lost));
  assert.equal(words({ rest: { result: "settled_at_100hz", cumulative: 9 } }), BENCH_TEXT.restSettled);
  assert.equal(resultView({ rest: { result: "settled_at_100hz", cumulative: 9 }, rest_note: "stop",
    verdict: { run_cleanup: { ok: true } } }).rest.note, "stop");
  assert.equal(resultView({ verdict: { run_cleanup: { ok: true } } }).rest, null);
  assert.equal(v.copyError, "disk");
  assert.equal(resultView({ kind: "distance", verdict: { run_cleanup: { ok: false } } }).distanceMissing, true);
});

// --- A1c-3: the MT source on the wheels (docs/plans/2026-11-27-bench-console.md 4.5 decision 12) -------------------
const UNITS = { L: { side: "left", motor_cpr: 4096, gear_ratio: 80, counts_per_wheel_rev: 327680, measured: false },
  R: { side: "right", motor_cpr: null, gear_ratio: null, counts_per_wheel_rev: 327680, measured: false,
    no_motor_cpr: "this side gives counts per wheel turn only" } };
const L = { axis: "L", source: "mt", seconds: 1, power_switch_in_hand: true, units: UNITS };

test("a wheel's distance in motor shaft turns or in counts, signed by the operator", () => {
  assert.equal(DEFAULT_SOURCE.L, "mt");
  assert.equal(DEFAULT_SOURCE.R, "mt");
  const t = runFields({ ...L, duty: "0.1", stop_turns: "0.5", count_sign: "1" });
  assert.deepEqual(t.problems, []);
  assert.deepEqual(t.fields.stop, { turns: 0.5 });
  assert.equal(t.fields.source, "mt");
  const c = runFields({ ...L, duty: "0.1", stop_unit: "counts", stop_counts: "2000", count_sign: "-1" });
  assert.deepEqual(c.problems, []);
  assert.deepEqual(c.fields.stop, { counts: 2000 });
  assert.equal(c.fields.count_sign, -1);
  // the hidden field is never read: counts shown, a turns value left behind does not go out
  const h = runFields({ ...L, duty: "0.1", stop_unit: "counts", stop_turns: "3", stop_counts: "", count_sign: "1" });
  assert.equal(runKind({ ...L, duty: "0.1", stop_unit: "counts", stop_turns: "3" }), "duty");
  assert.equal(h.fields.stop, undefined);
  // KTH in counts too
  assert.deepEqual(runFields({ ...M, duty: "0.2", stop_unit: "counts", stop_counts: "100", count_sign: "1" }).fields.stop,
    { counts: 100 });
});

test("a count stop is a whole number 1 .. 2^31-1; a turn below one count is the page's own problem", () => {
  for (const v of ["0", "-5", "12.5", "2147483648", "1e"]) {
    assert.ok(runFields({ ...L, duty: "0.1", stop_unit: "counts", stop_counts: v, count_sign: "1" }).problems
      .includes("stop_counts"), v);
  }
  assert.deepEqual(runFields({ ...L, duty: "0.1", stop_unit: "counts", stop_counts: "2147483647", count_sign: "1" })
    .problems, []);
  // L's CPR is 4096: 0.0001 turn is 0.41 count
  assert.ok(runFields({ ...L, duty: "0.1", stop_turns: "0.0001", count_sign: "1" }).problems
    .includes("stop_turns_too_small"));
  // R has no motor CPR: the page never guesses one -- its own problem, as the back end's no_motor_cpr (r1 P3-1)
  assert.deepEqual(runFields({ ...L, axis: "R", duty: "0.1", stop_turns: "0.0001", count_sign: "1" }).problems,
    ["no_motor_cpr"]);
});

test("the wheel turn beside an MT stop is derived from the console's units, shown only", () => {
  assert.equal(wheelTurns({ ...L, duty: "0.1", stop_turns: "80" }), 1); // 80 motor turns = 1 wheel turn (4096 x 80)
  assert.equal(wheelTurns({ ...L, duty: "0.1", stop_unit: "counts", stop_counts: "4096" }), 1 / 80);
  assert.equal(wheelTurns({ ...L, axis: "R", duty: "0.1", stop_turns: "1" }), null); // no motor CPR on R
  assert.equal(wheelTurns({ ...L, axis: "R", duty: "0.1", stop_unit: "counts", stop_counts: "327680" }), 1);
  assert.equal(wheelTurns({ ...M, duty: "0.2", stop_turns: "1", units: UNITS }), null); // KTH: no wheel
  assert.equal(wheelTurns({ ...L, units: null, duty: "0.1", stop_turns: "1" }), null);
  assert.equal(BENCH_TEXT.wheelTurns(1 / 80, false), "= 바퀴 0.0125 회전(추정값)");
});

test("an MT hold takes here and here +- N counts only", () => {
  assert.deepEqual(fieldState(L).holdTargets, MT_HOLD_TARGETS);
  assert.deepEqual(MT_HOLD_TARGETS, ["here", "rel"]);
  const r = runFields({ ...L, mode: "hold", hold_target: "rel", hold_value: "-200", count_sign: "1" });
  assert.deepEqual(r.problems, []);
  assert.deepEqual(r.fields.hold, { target: "rel:-200" });
  for (const t of ["zero", "abs"]) {
    assert.ok(runFields({ ...L, mode: "hold", hold_target: t, hold_value: "5", count_sign: "1" }).problems
      .includes("hold_target"), t);
  }
  assert.equal(runKind({ ...L, mode: "hold" }), "hold");
});

test("the turns <-> counts switch empties both stops; an MT measuring run and its marks", () => {
  assert.deepEqual(clearedOnChange("stop_unit"), ["stop_turns", "stop_counts"]);
  const m = runFields({ ...L, duty: "0.1", measure: true, count_sign: "1" });
  assert.equal(m.fields.measure, true);
  assert.equal(rangeMarkBefore({ ...L, duty: "0.1", measure: true }), "not_applicable"); // MT has no checked range
  assert.equal(rangeMarkBefore({ ...L, duty: "0.1", stop_turns: "1" }), "not_applicable");
  assert.equal(rangeMarkBefore({ ...M, duty: "0.2", stop_turns: "1" }), "unchecked");
  // a plain duty run on a wheel: shown on MT, sent as a duty run (the back end runs no source -- B1's meaning)
  const d = runFields({ ...L, duty: "0.1" });
  assert.deepEqual(d.problems, []);
  assert.equal(runKind({ ...L, duty: "0.1" }), "duty");
  assert.equal(d.fields.count_sign, undefined);
});

test("the MT advisories: shown and recorded, never a refusal", () => {
  assert.deepEqual(advice({ ...L, duty: "0.1", stop_turns: "1", count_sign: "1" }), ["mtUnverified"]);
  assert.deepEqual(advice({ ...L, mode: "hold", hold_target: "here", count_sign: "-1" }),
    ["mtUnverified", "countSignAgainst"]);
  assert.deepEqual(advice({ ...L, duty: "0.1" }), []); // a plain duty run measures nothing
  assert.deepEqual(advice({ ...M, duty: "0.2", stop_turns: "1", count_sign: "-1" }), ["rangeOff"]); // KTH: no MT advice
  assert.equal(adviceKey("mt_signal_unverified"), "mtUnverified");
  assert.equal(adviceKey("count_sign_against_board_encoder_sign"), "countSignAgainst");
  assert.equal(adviceKey("high_duty_distance_unverified"), "highDutyDistance");
  for (const k of ["mtUnverified", "countSignAgainst"]) assert.ok(BENCH_TEXT.advice[k]);
});

test("the MT result: the rest unchanged at 100 Hz, a held hold's time inside, the units", () => {
  const v = resultView({ kind: "hold", source: "mt", units: UNITS.L, closed: "ended",
    verdict: { run_cleanup: { ok: true, why: [], labels: [] } },
    hold: { verdict: { result: "held", why: ["mt_evidence_age"], evidence_age_ms: 1400,
      note: "MT 는 멈춰 있으면 읽기가 살아 있는지 확인할 수 없음", inside_s: 0.84, inside_share: 0.9 } },
    rest: { result: "unchanged_at_100hz", cumulative: 2048 } });
  assert.equal(v.source, "mt");
  assert.deepEqual(v.units, UNITS.L);
  assert.equal(v.holdVerdict.result, "held");
  assert.equal(v.holdVerdict.insideS, 0.84);
  assert.equal(v.holdVerdict.insideShare, 0.9);
  assert.match(v.holdVerdict.note, /읽기가 살아 있는지/);
  assert.equal(restWords(v.rest, BENCH_TEXT), BENCH_TEXT.restUnchanged);
  assert.match(BENCH_TEXT.restUnchanged, /0\.5 초 동안 카운트 그대로/);
  // a KTH result keeps its settled words and has no units
  const k = resultView({ kind: "distance", source: "kth", rest: { result: "settled_at_100hz", cumulative: 1 } });
  assert.equal(k.units, null);
  assert.equal(restWords(k.rest, BENCH_TEXT), BENCH_TEXT.restSettled);
});

test("the units the page showed go with an MT run; a side without a motor CPR is the page's own problem", () => {
  const t = runFields({ ...L, duty: "0.1", stop_turns: "1", count_sign: "1" });
  assert.deepEqual(t.fields.units_seen, UNITS.L);
  assert.equal(runFields({ ...L, duty: "0.1" }).fields.units_seen, undefined); // a plain duty run
  assert.equal(runFields({ ...M, duty: "0.2", stop_turns: "1", count_sign: "1", units: UNITS }).fields.units_seen,
    undefined); // KTH
  const r = { ...L, axis: "R" };
  assert.ok(runFields({ ...r, duty: "0.1", stop_turns: "0.4", count_sign: "1" }).problems.includes("no_motor_cpr"));
  assert.ok(runFields({ ...r, mode: "hold", hold_target: "here", count_sign: "1" }).problems.includes("no_motor_cpr"));
  assert.deepEqual(runFields({ ...r, duty: "0.1", stop_unit: "counts", stop_counts: "500", count_sign: "1" }).problems,
    []);
  assert.deepEqual(runFields({ ...r, duty: "0.1", measure: true, count_sign: "1" }).problems, []);
  assert.ok(BENCH_TEXT.problems.no_motor_cpr);
  assert.equal(BENCH_TEXT.distanceResultMt.reached, "카운트 기준 도달");
});

// what the screen does on each change (bench_dom.js): empty the keys clearedOnChange names, then read the form
function change(form, what, value) {
  const f = { ...form, [what === "stop_unit" ? "stop_unit" : what]: value };
  for (const k of clearedOnChange(what)) f[k] = k === "measure" || k === "same_setup" ? false : "";
  return f;
}

test("what is sent after the switches: turns <-> counts, L -> R, the source, counts distance -> hold -> duty", () => {
  let f = { ...L, duty: "0.1", stop_unit: "counts", stop_counts: "2000", count_sign: "1" };
  f = change(f, "stop_unit", "turns");
  f = change(f, "stop_unit", "counts");
  let r = runFields(f);
  assert.equal(runKind(f), "duty"); // the old 2000 never comes back
  assert.equal(r.fields.stop, undefined);
  // user 2026-11-30: an axis, source or mode change empties the duty only -- the stop and the sign keep their values
  f = { ...L, duty: "0.1", stop_unit: "counts", stop_counts: "2000", count_sign: "-1" };
  f = change(f, "axis", "R");
  assert.equal(runFields(f).fields.duty, 0.1); // kept (user 2026-11-30: no field cleared, none to retype)
  f.duty = "0.1";
  r = runFields(f);
  assert.deepEqual(r.fields.stop, { counts: 2000 });
  assert.equal(r.fields.count_sign, -1);
  f = change(f, "source", "none");
  f.duty = "0.1";
  assert.equal(runKind(f), "duty"); // the none source reads no stop
  assert.equal(runFields(f).fields.stop, undefined);
  f = change(f, "source", "mt");
  f.duty = "0.1";
  assert.equal(runKind(f), "distance"); // back on MT: the last stop is there again, shown in its field
  f = change(f, "mode", "hold");
  f = change(f, "mode", "duty");
  f.duty = "0.1";
  assert.deepEqual(runFields(f).fields.stop, { counts: 2000 });
});

test("bench_dom.js wires the stop unit and the counts field into the clearing", async () => {
  const { readFile } = await import("node:fs/promises");
  const src = await readFile(new URL("../js/bench_dom.js", import.meta.url), "utf8");
  assert.match(src, /"bn-stop-unit": "stop_unit"/);
  assert.match(src, /"bn-source": "source"/);
  assert.match(src, /if \(changed\) clearFields\(clearedOnChange\(changed\)\)/);
  assert.match(src, /stop_counts: "bn-stop-counts"/);
  assert.match(src, /stop_unit: v\("bn-stop-unit"\)/);
});

// --- A2-2: the KTH-invalid bit and the host encoder bypasses (docs/plans/2026-11-27-bench-console.md 4.6) -------------
const MK = { axis: "M", seconds: 1, power_switch_in_hand: true, window_lo: "-0.3", window_hi: "0.3" };

test("every soft check is off by default; a box under 고급 keeps one on (user 2026-11-30)", () => {
  // the KTH-invalid bypass is the back end's own for a source-none run on M or H: the source list stays the axis's two
  const f = fieldState({ ...MK, source: "none" });
  assert.deepEqual(f.sources, ["kth", "none"]);
  assert.equal(f.kthInvalid, true);
  assert.equal(f.holdOpen, false);
  assert.equal(fieldState({ ...MK, source: "kth" }).kthInvalid, false); // a measured run: never
  assert.equal(fieldState({ ...MK, source: "none", checks_on: ["kth_invalid"] }).kthInvalid, false);
  // a source-none run with a hold or a stop left: a duty run, the note says so, nothing of them is sent
  for (const left of [{ stop_turns: "0.5" }, { measure: true }, { mode: "hold", hold_target: "here", hold_kp: "1" }]) {
    const r = runFields({ ...MK, duty: "0.1", source: "none", ...left });
    assert.deepEqual(r.problems, []);
    assert.equal(r.fields.mode, "duty");
    assert.equal(r.fields.stop, undefined);
    assert.equal(r.fields.hold, undefined);
  }
  // the boxes: one per check, open on the axes it applies to, sent as checks_on only there
  assert.deepEqual(BYPASS.kth_zero, ["M", "H"]);
  assert.deepEqual(BYPASS.progress_watch, ["L", "R", "M", "H"]);
  assert.deepEqual(HOST_BYPASS, ["enc_stuck", "enc_polarity"]);
  assert.equal(fieldState({ axis: "L" }).bypassOpen.enc_stuck, true);
  assert.equal(fieldState({ axis: "M" }).bypassOpen.enc_stuck, false);
  assert.deepEqual(runFields({ axis: "L", duty: "0.1", seconds: 0.6, checks_on: ["enc_stuck", "kth_zero"] })
    .fields.checks_on, ["enc_stuck"]);
  for (const c of ["axis", "source", "mode", "sent"]) assert.deepEqual(bypassClearedOnChange(c), []);
  assert.deepEqual(clearedOnChange("kth_invalid"), []);
});

test("the result: the host bypass applied, and the KTH-invalid latch's three answers", () => {
  const v = resultView({ kind: "duty", bypass_host: ["enc_stuck"], verdict: { run_cleanup: { ok: true, why: [] } } });
  assert.deepEqual(v.resultBypassHost, ["enc_stuck"]);
  assert.equal(v.kthInvalidSeen, undefined); // not a KTH-invalid run
  for (const seen of [true, false, null]) {
    const k = resultView({ kind: "duty", kth_invalid_seen: seen, verdict: { run_cleanup: { ok: true, why: [] } } });
    assert.equal(k.kthInvalidSeen, seen);
    assert.ok(BENCH_TEXT.kthSeen[String(seen)]);
  }
  assert.equal(adviceKey("kth_invalid_bypassed"), "kthInvalid");
  assert.equal(adviceKey("lift_load_holding_premise"), "liftHolding");
});

test("the bypasses stay after a start, and a hold field left behind a KTH-invalid run is not sent (user 2026-11-30)", () => {
  assert.deepEqual(bypassClearedOnChange("sent"), []);
  for (const k of ["hold_value", "hold_cap", "hold_kp", "hold_deadband"]) {
    const r = runFields({ ...MK, duty: "0.1", bypass: ["kth_invalid"], [k]: "1" });
    assert.deepEqual(r.problems, [], k);
    assert.equal(r.fields.hold, undefined, k);
  }
  assert.ok(BENCH_TEXT.advice.liftHolding.includes("자잠김"));
  assert.equal(/확인하세요/.test(BENCH_TEXT.advice.liftHolding), false); // a note, not a request
});

test("no limit fields; a hold's cap starts at 0.25 on every axis and each axis keeps its own (user 2026-11-30)", async () => {
  const { readFile } = await import("node:fs/promises");
  const src = await readFile(new URL("../js/bench_dom.js", import.meta.url), "utf8");
  assert.doesNotMatch(src, /bn-duty-max|bn-time-max/); // the back end fills the limits from the run
  assert.match(src, /export const HOLD_CAP_DEFAULT = \{ L: "0\.15", R: "0\.15", M: "0\.15", H: "0\.15" \};/);
  assert.match(src, /mounted\.holdCap\[lo\.dataset\.axis\] = document\.getElementById\("bn-hold-cap"\)\.value;/);
  assert.match(src, /el\("details", \{ id: "bn-adv" \}/); // gains, window, checks and setup folded under 고급
  assert.doesNotMatch(src, /\.open = true|open: true/); // folded by default
});

test("why the start is off: the lease, the state, a run, a send, readiness, a latch (user 2026-11-30)", () => {
  const ok = { ready: true, lease: { client_id: "me" }, board: { mode: "DISARMED" } };
  assert.equal(startBlocked({ lease: true, state: ok, runPending: false }), null);
  assert.equal(startBlocked({ lease: false, state: { ...ok, lease: null }, runPending: false }), "no_lease");
  assert.equal(startBlocked({ lease: false, state: ok, runPending: false }), "lease_other");
  assert.equal(startBlocked({ lease: true, state: null, runPending: false }), "no_state");
  assert.equal(startBlocked({ lease: true, state: { ...ok, run: {} }, runPending: false }), "running");
  assert.equal(startBlocked({ lease: true, state: ok, runPending: true }), "sending");
  assert.equal(startBlocked({ lease: true, state: { ...ok, ready: false }, runPending: false }), "not_ready");
  assert.equal(startBlocked({ lease: true, state: { ...ok, board: { mode: "FAULT" } }, runPending: false }), "latched");
  assert.equal(startBlocked({ lease: true, state: ok, runPending: false, clearPending: true }), "clearing");
  assert.equal(startBlocked({ lease: true, state: { ...ok, clear: { phase: "sent" } }, runPending: false }), "clearing");
  for (const k of ["no_lease", "lease_other", "no_state", "running", "sending", "not_ready", "latched", "clearing"]) {
    assert.ok(BENCH_TEXT.startWhy[k], k);
  }
});

test("the page takes a free lease by itself, once every 3 s, never one another console holds", () => {
  const w = { session: "bench" };
  const free = { lease: null };
  assert.equal(shouldTakeLease({ welcome: w, lease: false, state: free, lastAskMs: null, nowMs: 0 }), true);
  assert.equal(shouldTakeLease({ welcome: w, lease: false, state: free, lastAskMs: 0, nowMs: 2999 }), false);
  assert.equal(shouldTakeLease({ welcome: w, lease: false, state: free, lastAskMs: 0, nowMs: 3000 }), true);
  assert.equal(shouldTakeLease({ welcome: w, lease: true, state: free, lastAskMs: null, nowMs: 0 }), false);
  assert.equal(shouldTakeLease({ welcome: w, lease: false, state: { lease: { client_id: "x" } }, lastAskMs: null,
    nowMs: 0 }), false);
  assert.equal(shouldTakeLease({ welcome: { session: "vehicle" }, lease: false, state: free, lastAskMs: null,
    nowMs: 0 }), false);
  assert.equal(shouldTakeLease({ welcome: { ...w, capabilities: { control: false } }, lease: false, state: free,
    lastAskMs: null, nowMs: 0 }), false);
  // Codex auto-lease r1: one request in flight, never after a release by hand, the page shown, this epoch's state
  const base = { welcome: { session: "bench", session_epoch: 7 }, lease: false, state: { lease: null, session_epoch: 7 },
    lastAskMs: null, nowMs: 0 };
  assert.equal(shouldTakeLease(base), true);
  assert.equal(shouldTakeLease({ ...base, inFlight: true }), false);
  assert.equal(shouldTakeLease({ ...base, released: true }), false);
  assert.equal(shouldTakeLease({ ...base, shown: false }), false);
  assert.equal(shouldTakeLease({ ...base, state: { lease: null, session_epoch: 6 } }), false);
  assert.deepEqual(RUN_DEFAULTS, { duty: "0.1", seconds: "1" });
});

test("the trapezoid's time: empty is the default, a number under 고급 goes out, a bad one is a problem (2026-11-30)", () => {
  assert.equal("ramp_s" in runFields({ axis: "M", duty: "0.2", seconds: "1" }).fields, false);
  assert.equal(runFields({ axis: "L", duty: "0.5", seconds: "3", ramp_s: "2" }).fields.ramp_s, 2);
  assert.equal(runFields({ axis: "M", duty: "0.2", seconds: "1", ramp_s: "0" }).fields.ramp_s, 0); // off
  assert.ok(runFields({ axis: "M", duty: "0.2", seconds: "1", ramp_s: "-1" }).problems.includes("ramp_s"));
  assert.deepEqual(runFields({ axis: "M", seconds: "2", mode: "hold", hold_target: "here", ramp_s: "-1" }).problems, []);
  assert.ok(BENCH_TEXT.rampS.includes("0.5"));
  assert.ok(BENCH_TEXT.problems.ramp_s);
});

test("an empty clear cause goes out as the default text, never a page refusal (user 2026-11-30)", async () => {
  const { b, welcome } = rig();
  welcome(BENCH);
  const r = b.clearFaults("   ");
  assert.deepEqual(r.problems, []);
  assert.ok(r.sent);
  assert.equal(CLEAR_CAUSE_DEFAULT, "벤치 고장 해제");
  assert.ok(!BENCH_TEXT.cause.includes("필수"));
});

test("a hold or a stop the source cannot carry is said beside Start as the timed duty run it becomes (Codex r1 P2-3)", () => {
  const f = { axis: "H", seconds: "1", mode: "hold", hold_cap: "0.13", duty: "-0.18", stop_counts: "100",
    source: "none" }; // source none: the KTH-invalid bypass is the back end's own
  const n = runNote(f);
  assert.deepEqual(n, { why: "kth_invalid", duty: -0.18, seconds: 1 });
  assert.ok(BENCH_TEXT.runNote(n).includes("-0.18"));
  assert.equal(runNote({ axis: "H", seconds: "1", duty: "0.1" }), null); // a plain duty run: nothing to say
  assert.equal(runNote({ axis: "M", seconds: "1", mode: "hold", hold_target: "here" }), null); // a real hold
});

test("a target the source has no meaning for is a problem, never turned into here (Codex r1 P2-4)", () => {
  const r = runFields({ axis: "L", seconds: "1.3", mode: "hold", hold_target: "abs", hold_value: "120" });
  assert.ok(r.problems.includes("hold_target"));
});

test("bench_dom.js: typos survive an axis trip, a release by hand stops the take", async () => {
  const { readFile } = await import("node:fs/promises");
  const src = await readFile(new URL("../js/bench_dom.js", import.meta.url), "utf8");
  assert.match(src, /e\.dataset\.bad = val === "NaN" \? "1" : "";/);
  assert.match(src, /released: leaseReleased/);
  assert.doesNotMatch(src, /tgtSel\.value = ""/);
  assert.doesNotMatch(src, /modeSel\.value = "duty";/); // a hold whose source went stays picked (r2 P2-3)
  assert.match(src, /lastAskMs: lastAsk\(mounted\.leaseAskMs, leaseManualMs\)/); // a take by hand counts (r2 P2-2)
  const main = await readFile(new URL("../js/main.js", import.meta.url), "utf8");
  assert.match(main, /noteLeaseButton\(m\.session\.hasLease\);/);
});

// bench14 (user 2026-11-30): the drivers' handling goes out as chosen, a value not offered is a problem
test("the overheat, overcurrent and slew choices go out as picked and a stray value is refused", async () => {
  const { DRV_DEFAULTS, SLEW_CHOICES } = await import("../js/bench.js");
  const base = { axis: "M", source: "kth", mode: "duty", duty: "0.1", seconds: "2" };
  const r = runFields({ ...base, tsd: "latch", ocp: "retry", slew: "1.2" });
  assert.deepEqual(r.problems, []);
  assert.equal(r.fields.tsd, "latch");
  assert.equal(r.fields.ocp, "retry");
  assert.equal(r.fields.slew, 1.2);
  const d = runFields({ ...base, ...DRV_DEFAULTS });
  assert.deepEqual([d.fields.tsd, d.fields.ocp, d.fields.slew], ["retry", "latch", 6.7]);
  assert.deepEqual(SLEW_CHOICES, [1.2, 6.7, 11.4, 17]);
  const bad = runFields({ ...base, tsd: "off", ocp: "x", slew: "5" });
  assert.deepEqual(bad.problems, ["tsd", "ocp", "slew"]);
  const none = runFields(base);
  assert.equal(none.fields.tsd, undefined); // an absent choice is the back end's default
});

test("the heat line names the first driver fault, the current before it and the overheat share", async () => {
  const { heatLine } = await import("../js/bench.js");
  assert.equal(heatLine(null), null);
  assert.equal(heatLine({ first_fault_s: 3.15, first_status: 0xe2, mean_ma: 2152, max_ma: 2773, tsd_share: 0.34,
    driven_s: 19.95 }), "열: 첫 드라이버 이상 3.15 s (0xE2) · 그때까지 평균 2.15 A, 최대 2.77 A · 과열 표본 34 % · 구동 19.95 s");
  assert.match(heatLine({ first_fault_s: null, first_status: null, mean_ma: 900, max_ma: 1200, tsd_share: 0,
    driven_s: 5 }), /^열: 드라이버 이상 없음 · /);
  const v = resultView({ verdict: { run_cleanup: { ok: true, why: [] } }, heat: { first_fault_s: 1 }, tsd: "latch",
    ocp: "latch", slew: 6.7 });
  assert.equal(v.heat.first_fault_s, 1);
  assert.deepEqual(v.drv, { tsd: "latch", ocp: "latch", slew: 6.7 });
});

test("a hold keeps its own time slot apart from the duty runs and starts at 30 s", async () => {
  const { timeSlot, HOLD_SECONDS_DEFAULT } = await import("../js/bench.js");
  assert.equal(timeSlot("hold"), "hold");
  assert.equal(timeSlot("duty"), "duty");
  assert.equal(HOLD_SECONDS_DEFAULT, "30");
  const src = await import("node:fs").then((fs) => fs.readFileSync(new URL("../js/bench_dom.js", import.meta.url),
    "utf8"));
  assert.match(src, /slot === "hold" \? HOLD_SECONDS_DEFAULT\s*: slot === "speed" \? SPEED_SECONDS_DEFAULT : slot === "home" \? HOME_SECONDS_DEFAULT\s*: RUN_DEFAULTS\.seconds/);
});

test("the start waits while the drivers re-initialise or a hot one cools (bench14)", () => {
  const st = { ready: true, board: { mode: "DISARMED", drivers_ready: false } };
  assert.equal(startBlocked({ lease: true, state: st, runPending: false }), "drivers");
  assert.equal(startBlocked({ lease: true, state: { ready: true, board: { mode: "DISARMED", drivers_ready: true } },
    runPending: false }), null);
  assert.ok(BENCH_TEXT.startWhy.drivers);
});

// 2026-12-02: a speed run -- a wheel on its MT count, the target rev/s, the cap at most 0.2, the gains optional
test("a speed run goes out with its target, cap and gains and refuses what the loop cannot use", async () => {
  const { SPEED_DEFAULTS, speedLine, speedResultLine, timeSlot, SPEED_SECONDS_DEFAULT } = await import("../js/bench.js");
  const base = { axis: "L", source: "mt", mode: "speed", seconds: "10", speed_rps: "30" };
  assert.equal(runKind(base), "speed");
  const r = runFields({ ...base, speed_cap: "0.15", speed_kp: "0.003", speed_ki: "0.05", count_sign: "-1" });
  assert.deepEqual(r.problems, []);
  assert.equal(r.fields.mode, "speed");
  assert.equal(r.fields.duty, 0.15);
  assert.deepEqual(r.fields.speed, { rps: 30, kp: 0.003, ki: 0.05 });
  assert.equal(r.fields.count_sign, -1);
  assert.equal(runFields(base).fields.duty, Number(SPEED_DEFAULTS.cap)); // an empty cap: the default 0.2
  assert.deepEqual(runFields({ ...base, speed_rps: "0" }).problems, ["speed_rps"]);
  assert.deepEqual(runFields({ ...base, speed_cap: "1.5" }).problems, ["speed_cap"]);
  assert.deepEqual(runFields({ ...base, speed_cap: "1.0" }).problems, []); // the wheel's bench limit 1.0
  assert.equal(runFields({ ...base, memo: "  VM 12.4 V  " }).fields.memo, "VM 12.4 V");
  assert.equal(runFields(base).fields.memo, undefined);
  assert.deepEqual(runFields({ ...base, speed_kp: "-1" }).problems, ["speed_kp"]);
  // KTH axes and a wheel on source none stay duty runs
  assert.equal(runKind({ ...base, axis: "M", source: "kth" }), "duty");
  assert.equal(runKind({ ...base, source: "none" }), "duty");
  // a speed run picked where it cannot run never goes out as a duty run with an old duty (Codex speed r1 P1)
  assert.ok(runFields({ ...base, axis: "M", source: "kth", duty: "0.8" }).problems.includes("speed_not_open"));
  assert.ok(runFields({ ...base, source: "none", duty: "0.8" }).problems.includes("speed_not_open"));
  assert.ok(runFields({ ...base, speed_cap: "0.00001" }).problems.includes("speed_cap"));
  assert.equal(timeSlot("speed"), "speed");
  assert.equal(SPEED_SECONDS_DEFAULT, "10");
  assert.equal(speedLine({ target_rps: 30, rps: 29.46, duty: 0.1234 }), "목표 30.0 rev/s · 측정 29.5 rev/s · 듀티 0.123");
  assert.equal(speedLine(null), null);
  assert.match(speedResultLine({ settled: true, settle_s: 1.5, mean_rps: 30.02, std_rps: 0.41, target_rps: 30,
    error_rps: 0.02, error_pct: 0.07, peak_duty: 0.11, kp: 0.002, ki: 0.02, cap: 0.2 }),
  /^정착 1\.50 s · 안정 구간 평균 30\.02 ± 0\.41 rev\/s · 목표 30 대비 \+0\.02 rev\/s/);
  const v = resultView({ verdict: { run_cleanup: { ok: true, why: [] } }, speed: { mean_rps: 1 } });
  assert.deepEqual(v.speed, { mean_rps: 1 });
});

test("the count sign against the board's shows beside the choice, never as a check (2026-12-02)", async () => {
  const fs = await import("node:fs");
  const src = fs.readFileSync(new URL("../js/bench_dom.js", import.meta.url), "utf8");
  assert.match(src, /id: "bn-sign-warn", hidden: true, text: T\.advice\.signAgainstStrong/);
  assert.match(src, /getElementById\("bn-sign-warn"\)\.hidden = !\(signed && fs\.mt && f\.count_sign === "-1"\)/);
  assert.ok(BENCH_TEXT.advice.signAgainstStrong.includes("막지는 않음"));
});

// bench16 (lead 2026-12-02): the board's current limit on a duty or speed run, empty for the back end's default; a
// hold sends its own (hold.ilim), never run_ilim
test("a duty or speed run carries its current limit, a hold does not", () => {
  const speed = { axis: "L", source: "mt", mode: "speed", seconds: "10", speed_rps: "30" };
  assert.equal(runFields(speed).fields.run_ilim, undefined); // the back end's default (4 A on a speed run)
  assert.equal(runFields({ ...speed, run_ilim: "3.5" }).fields.run_ilim, 3.5);
  assert.deepEqual(runFields({ ...speed, run_ilim: "-1" }).problems, ["run_ilim"]);
  assert.deepEqual(runFields({ ...speed, run_ilim: "NaN" }).problems, ["run_ilim"]);
  const duty = { axis: "L", source: "", mode: "duty", seconds: "5", duty: "1.0", run_ilim: "0" };
  assert.equal(runFields(duty).fields.run_ilim, 0);
  const hold = { axis: "M", source: "kth", mode: "hold", seconds: "5", run_ilim: "3" };
  assert.equal(runFields(hold).fields.run_ilim, undefined);
  assert.ok(BENCH_TEXT.problems.run_ilim && BENCH_TEXT.runIlim);
});

// 2026-12-03: a homing -- the lift on its KTH count, every setting optional, no duty, run_ilim or ramp beside it
test("a homing goes out with only the settings typed and never as a duty run", async () => {
  const { HOME_DEFAULTS, HOME_SECONDS_DEFAULT, homeLine, homeResultLine, timeSlot } = await import("../js/bench.js");
  const base = { axis: "H", source: "kth", mode: "home", seconds: "", duty: "0.8", run_ilim: "4", ramp_s: "1" };
  assert.equal(runKind(base), "home");
  const r = runFields(base);
  assert.deepEqual(r.problems, []);
  assert.equal(r.fields.mode, "home");
  assert.deepEqual(r.fields.home, {});
  assert.equal(r.fields.duty, undefined); // its cap is home.cap
  assert.equal(r.fields.run_ilim, undefined); // its limit is home.ilim
  assert.equal(r.fields.ramp_s, undefined);
  assert.equal(r.fields.count_sign, 1);
  assert.equal(r.fields.seconds, 10); // an emptied time: the homing's own 10 s, never the duty runs' 1 s
  const typed = runFields({ ...base, home_down_sign: "1", home_cap: "0.08", home_ilim: "2", home_rps: "1.5",
    home_backoff_turns: "1", home_still_s: "0.5", home_slow_ratio: "0.3", home_bottom_a: "0.6" });
  assert.deepEqual(typed.fields.home, { down_sign: 1, cap: 0.08, ilim: 2, rps: 1.5, backoff_turns: 1, still_s: 0.5,
    slow_ratio: 0.3, bottom_a: 0.6 });
  assert.deepEqual(runFields({ ...base, home_down_sign: "0" }).problems, ["home_down_sign"]);
  assert.deepEqual(runFields({ ...base, home_cap: "-0.1" }).problems, ["home_cap"]);
  assert.deepEqual(runFields({ ...base, home_slow_ratio: "1" }).problems, ["home_slow_ratio"]);
  assert.deepEqual(runFields({ ...base, home_slow_ratio: "0" }).problems, ["home_slow_ratio"]);
  assert.equal(HOME_DEFAULTS.slow_ratio, "0.2");
  // the result's help says a hand slowing the lift reads as a bottom (lead 2026-12-03)
  assert.match(BENCH_TEXT.home.resultHelp, /손으로 잡아.*바닥으로 읽음/);
  assert.deepEqual(runFields({ ...base, home_bottom_a: "x" }).problems, ["home_bottom_a"]);
  // a homing picked where it cannot run never goes out as a duty run with an old duty (Codex home design P2)
  assert.ok(runFields({ ...base, axis: "M" }).problems.includes("home_not_open"));
  assert.ok(runFields({ ...base, source: "none" }).problems.includes("home_not_open"));
  assert.ok(runFields({ ...base, axis: "L", source: "mt" }).problems.includes("home_not_open"));
  assert.equal(timeSlot("home"), "home");
  assert.equal(HOME_SECONDS_DEFAULT, "10");
  assert.equal(HOME_DEFAULTS.cap, "0.06");
  assert.equal(HOME_DEFAULTS.ilim, "1.5");
  assert.equal(homeLine({ phase: "down", count: 120, duty: -0.0512, limited: true }),
    "내리는 중 · 카운트 120 · 듀티 -0.051 · 전류 제한 중");
  assert.equal(homeLine(null), null);
  assert.match(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 2.31, bottom_count: -15,
    bottom_window_a: 0.82, travel_counts: 9000, origin_count: 2040, backoff_counts: 2055, peak_current_a: 1.21 }),
  /^원점 잡음 · 바닥 2\.31 s · 카운트 -15 · 바닥 구간 평균 0\.82 A · 바닥까지 9000 카운트 · 원점 카운트 2040\(바닥에서 2055\) · 최고 전류 1\.21 A$/);
  // the soft bottom's speeds (lead 2026-12-03): measured free speed and the motion's share at the judgement
  assert.match(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 2.31, bottom_count: -15,
    bottom_window_a: 0.82, free_rps: 1.98, bottom_rule: "slowed", bottom_speed_ratio: 0.14, travel_counts: 9000,
    origin_count: 2040, backoff_counts: 2055, peak_current_a: 1.21 }),
  /바닥 구간 평균 0\.82 A · 자유 하강 1\.98 rev\/s · 판정 때 움직임 14 % · 바닥까지 9000 카운트 · 원점/);
  assert.match(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 1.2, bottom_count: -15,
    bottom_window_a: 0.82, free_rps: 1.19, bottom_ref_rps: 2, bottom_window_counts: 310, bottom_rule: "slowed",
    bottom_speed_ratio: 0.15, travel_counts: 4000, origin_count: 2040, backoff_counts: 2055, peak_current_a: 1.21 }),
  /자유 하강 1\.19 rev\/s · 판정 때 움직임 15 %\(기준 2 rev\/s\) · 판정 창 카운트 폭 310 · 바닥까지/);
  assert.match(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 0.7, bottom_count: 3,
    bottom_window_a: 0.5, free_rps: null, bottom_rule: "standing", bottom_speed_ratio: null, travel_counts: 140,
    origin_count: 2051, backoff_counts: 2048, peak_current_a: 0.6 }), /바닥까지 140 카운트\(자유 하강 없음/);
  assert.doesNotMatch(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 0.7, bottom_count: 3,
    bottom_window_a: 0.5, free_rps: null, bottom_rule: "standing", bottom_speed_ratio: null, travel_counts: 140,
    origin_count: 2051, backoff_counts: 2048, peak_current_a: 0.6 }), /판정 때 움직임/);
  assert.doesNotMatch(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 2, bottom_count: 3,
    bottom_window_a: 0.5, free_rps: 1.9, bottom_rule: "slowed", bottom_speed_ratio: 0.1, travel_counts: 5,
    origin_count: 2051, backoff_counts: 2048, peak_current_a: 0.6 }), /자유 하강 없음/);
  assert.match(homeResultLine({ outcome: "origin_unconfirmed", bottom_found: true, bottom_s: 1, bottom_count: 0,
    bottom_window_a: 0.5, travel_counts: 900, backoff_end_count: 2050, origin_count: null, peak_current_a: 0.6 }),
  /올림 도달 카운트 2050/);
  assert.match(homeResultLine({ outcome: "ended_early", bottom_found: false, peak_current_a: 0.1 }), /정상 끝이 아님/);
  assert.match(homeResultLine({ outcome: "homed", bottom_found: true, bottom_s: 0.4, bottom_count: 3,
    bottom_window_a: 0.5, travel_counts: 2, origin_count: 2051, backoff_counts: 2048, peak_current_a: 0.6 }),
  /자유 하강 없음/);
  assert.match(homeResultLine({ outcome: "bottom_not_found", bottom_found: false, peak_current_a: 0.1 }),
    /^바닥 못 찾음 · 최고 전류 0\.1 A$/);
  assert.match(homeResultLine({ outcome: "wrong_direction", bottom_found: false, peak_current_a: 0.2 }), /^방향 반대로 멈춤/);
  const v = resultView({ verdict: { run_cleanup: { ok: true, why: [] } }, home: { outcome: "homed" } });
  assert.deepEqual(v.home, { outcome: "homed" });
  for (const k of ["home_not_open", "home_down_sign", "home_cap", "home_ilim", "home_rps", "home_backoff_turns",
    "home_still_s", "home_slow_ratio", "home_bottom_a"]) {
    assert.ok(BENCH_TEXT.problems[k], k);
  }
});
