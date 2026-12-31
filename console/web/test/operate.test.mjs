import assert from "node:assert/strict";
import { test } from "node:test";
import { rejectText } from "../js/profile.js";
import { hubRequest } from "../js/hub.js";
import { centreOf, createOperateTask, faceOf, limitsOf, nextOfOperate, operateRequest, operateScene, operateView, placesNow, startPlaces } from "../js/operate.js";

const ME = "me";
const MARKS = { pallet: [4, 3, 90], drop: [6, 1, 0] };
const SIZE = { depth_m: 0.295, width_m: 0.455 };
const HUB = { mode: "operating", child: { mode: "operating", listening: true }, switching: null, failed: null, survey: { drive_map: { map_id: "m1" }, registered: { map_id: "m1", pending: false } } };
// the vehicle of the operating run, standing with both places taken and the camera's way there
const real = (over = {}, place = {}) => ({ session_epoch: 7, control_gen: 1, targets_revision: 3, register_serial: 2, still_serial: 5, mode: "PAUSED", standing: true,
  permit: { state: "OFF", reason: null, start_rearms: false }, why: null, lease: { holder: null }, mission: { status: "idle", mission_id: null, phase: null, end_reason: null },
  field_recovery: null, relocalize_generation: null, relocalize_ready: null, relocalize: { state: "idle", generation: null }, operator_request: null, self_checks: [], bypassed: [], operator_start: false,
  c_relook: null, recognition_handoff: null, map: { pose: { x_m: 1, y_m: 2, yaw_rad: 0.5 }, site_map: { map_id: "m1" } },
  recognition: { approved: true, candidates: [], observe: null, registration: { targets_revision: 3, register_serial: 2, stage: "B", candidate_id: null, valid: true, from_map: true } },
  b_confirm: { pallet_id: "P1", register_serial: 2, key: "k", goes_on: true },
  placement: { rev: 4, pallet_id: "P1", drop_id: "D1", default_kind: "bundled", kinds: [{ id: "bundled", ...SIZE, support: "floor" }], supports: [{ id: "floor" }], start_bypass: [], camera_missing: false,
    pallet: { id: "P1", kind: "bundled", support: "floor", pose: centreOf(MARKS.pallet, SIZE), register_serial: 2 }, drop: { id: "D1", support: "floor", pose: centreOf(MARKS.drop, SIZE) },
    check: { rev: 4, item: null, state: "ok", path: [[0, 0, 1], [1, 0, 1]] }, ...place }, ...over });

// a vehicle that takes every request: the names asked for, in order, after one press
function truck(state, { hub = HUB, job = {}, answer = null } = {}) {
  let t = 10000;
  const task = createOperateTask({ now: () => t });
  task.enter();
  const s = { state, hub, asked: [], sent: [], task, press: (kind = "start", more = {}) => task.press(kind, s.state, { ...MARKS, ...job, ...more, ...(s.state ? {} : { program: (x) => Boolean(x.permit) }) }) };
  const mine = () => s.state?.lease?.holder === ME;
  const take = {
    mode: () => { s.hub = HUB; s.state = s.after ?? real(); },
    lease: () => { s.state = { ...s.state, lease: { holder: ME } }; },
    fault_clear: () => { s.state = { ...s.state, control_gen: s.state.control_gen + 1, ...(s.held ? {} : { why: { tone: "bad", text: "정지: 결함 지움", faults: [], clear: false } }) }; },
    rearm: () => { s.state = { ...s.state, mode: "PAUSED", control_gen: s.state.control_gen + 1, why: null, permit: { state: "OFF", reason: null, start_rearms: false } }; },
    recovery: () => { s.state = { ...s.state, field_recovery: null, relocalize_generation: 9, relocalize_ready: false, placement: { ...s.state.placement, pallet: null } }; s.soon = () => { s.state = { ...s.state, relocalize_ready: true }; }; },
    relocalize_declare: () => { s.state = { ...s.state, ...(s.declared ?? { relocalize_ready: true }) }; },
    start_place: () => { s.state = { ...s.state, start_choice: { ...s.state.start_choice, said: true } }; },
    mission_resume: () => { s.state = { ...s.state, operator_wait: { ...s.state.operator_wait, resume: true } }; },
    relocalize: () => { s.state = { ...s.state, relocalize_generation: null }; },
    place: (f) => { const p = s.state.placement; s.state = { ...s.state, placement: { ...p, rev: p.rev + 1, check: { rev: p.rev + 1, item: null, state: "ok" }, [f.item]: { id: f.id, pose: f.pose, register_serial: 2, ...(f.camera === false ? { no_camera: true } : {}) } },
      ...(f.camera === false ? { recognition: { ...s.state.recognition, registration: null } } : {}) }; },
    check_bypass: (f) => { s.state = { ...s.state, bypassed: [...s.state.bypassed, f.check] }; },
    operator_start: () => { s.state = { ...s.state, operator_start: true }; },
    mission_submit: () => { s.state = { ...s.state, mission: { status: "accepted", mission_id: "M1", phase: "planning", end_reason: null } }; },
    recognize: () => { s.state = { ...s.state, c_relook: { goes_on: true, state: "observing" } }; },
  };
  Object.defineProperty(s, "now", { get: () => t });
  s.run = async (n = 25) => {
    for (let i = 0; i < n; i += 1) {
      t += 2000;
      s.soon?.(); s.soon = null;
      if (s.state) task.observe(s.state, s.hub);
      task.step(s.state, { hub: s.hub, hasLease: mine(), doing: null }, (what, _f, j) => {
        const r = operateRequest(what, { job: j, st: s.state, targets: null });
        s.asked.push(what); s.sent.push(r);
        const no = answer?.(what);
        if (no) return Promise.resolve(no);
        take[r.type === "relocalize_confirm" ? "relocalize" : r.type](r.fields);
        return Promise.resolve({ t: "ack" });
      });
      await new Promise((ok) => { setImmediate(ok); });
    }
    return s.asked;
  };
  return s;
}

test("one press on a console that drives by hand: the run comes up, the places go, and the mission starts", async () => {
  const s = truck(null, { hub: { ...HUB, mode: "teleop" } });
  s.after = real({ relocalize_generation: 1, relocalize_ready: true }, { pallet: null, drop: null });
  s.press();
  assert.deepEqual(await s.run(), ["mode", "lease", "relocalize", "place_pallet", "place_drop", "confirm", "submit"]);
  assert.equal(s.task.job, null);
  assert.deepEqual(s.sent[0], { to: "hub", type: "mode", fields: { to: "operating", narrow_aisle: false } });
  const put = s.sent[3].fields; // the vehicle's place is the pallet's middle, half its depth behind the face
  assert.deepEqual([put.item, put.kind, put.pose.map((x) => Math.round(x * 1e4) / 1e4)], ["pallet", "bundled", [4, 3.1475, 1.5708]]);
  assert.deepEqual(s.sent[5].fields, { pallet_id: "P1", targets_revision: 3, register_serial: 2, still_serial: 5, b_key: "k", goes_on: true });
});

test("the next pallet goes in the same run: a finished mission's own latch goes with the press", async () => {
  const s = truck(real({ mode: "STOPPED", permit: { state: "LATCHED", reason: "mission_end:complete", start_rearms: true }, mission: { status: "done", mission_id: "M0", phase: "complete", end_reason: "complete" } }));
  s.press();
  assert.deepEqual(await s.run(), ["lease", "rearm", "confirm", "submit"]);
});

test("a STOP pressed after the press ends it: nothing more is asked", async () => {
  const s = truck(real({ operator_start: false }), { answer: (w) => { if (w !== "confirm") return null; s.state = { ...s.state, mode: "STOPPED", control_gen: 2, permit: { state: "LATCHED", reason: "stop", start_rearms: false } }; return { t: "reject", reason: "stopped" }; } });
  s.press();
  assert.deepEqual(await s.run(), ["lease", "confirm"]);
  assert.equal(s.task.job, null);
});

test("the forks of a run that broke off: the press waits for a person's word, and the button carries it", async () => {
  const s = truck(real({ field_recovery: 3 }));
  s.press();
  assert.deepEqual(await s.run(), []);
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS });
  assert.deepEqual([card.go.label, card.go.act], ["포크 비었음, 시작", "start_clear"]);
  s.press("start", { forksClear: true });
  // the place on the map is asked for again: the vehicle takes the pallet off its map with the recovery
  assert.deepEqual(await s.run(), ["lease", "recovery", "relocalize", "place_pallet", "confirm", "submit"]);
  assert.deepEqual(s.sent[1].fields, { recovery_id: 3, action: "done" });
});

test("without the camera's way nothing starts by itself on the map's place; the person may say so", async () => {
  const s = truck(real({ recognition: { approved: true, candidates: [], observe: null, registration: null } }, { start_bypass: ["d5_pocket"] }));
  s.press();
  assert.deepEqual(await s.run(), ["lease"]);
  assert.match(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true }).title, /길을 찾고/);
  s.press("start", { camera: false });
  assert.deepEqual((await s.run()).slice(1), ["place_pallet", "bypass", "confirm", "submit"]);
  assert.equal(s.sent[1].fields.camera, false);
});

test("a truck without its tilt sensor starts too, with the same press, and the card says it is off", async () => {
  const s = truck(real({ imu_unqualified: true }));
  assert.match(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true }).mid, /기울어도 스스로 서지 않습니다/);
  s.press();
  assert.deepEqual(await s.run(), ["lease", "bypass", "confirm", "submit"]);
  assert.deepEqual(s.sent[1].fields, { check: "imu", on: true, for_start: true });
});

test("a start refused with the way there does not blame the way", async () => {
  const s = truck(real(), { answer: (what) => (what === "submit" || what === "confirm" ? { t: "reject", reason: "not_ready:x" } : null) });
  s.press();
  await s.run();
  const said = (step) => operateView({ st: s.state, hub: HUB, task: { job: { kind: "start", ...MARKS, at: 0 }, refused: step && { step, why: "not_ready:x" } }, marks: MARKS, hasLease: true, now: 41000 });
  assert.match(said("submit").title, /아직 출발하지 않았습니다/);
  assert.match(said(null).title, /갈 길이 아직 없습니다/);
});

test("a start the vehicle keeps refusing says why and what to do within seconds, not after the usual search", async () => {
  const s = truck(real(), { answer: (what) => (what === "submit" ? { t: "reject", reason: "not_ready:x" } : null) });
  s.press();
  const card = () => operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true, now: s.now });
  await s.run(4);
  assert.match(card().title, /길을 찾고/); // one refusal says nothing yet
  await s.run(12);
  assert.match(card().title, /아직 출발하지 않았습니다/);
  assert.ok(card().text.startsWith(`${rejectText("not_ready:").replace(/ \(.*\)$/, "")}.`), card().text);
  assert.match(card().text, /STOP/);
});

test("a way found and no registration from the vehicle: the card says so and what brings it, not that there is no way", async () => {
  const s = truck(real({ recognition: { approved: true, candidates: [], observe: null, registration: null } }, { check: { rev: 4, state: "ok" } }));
  s.press();
  const card = () => operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true, now: s.now });
  await s.run(4);
  assert.match(card().title, /길을 찾고/);
  await s.run(40);
  assert.match(card().title, /팔레트 자리를 등록하지 못하고/);
  assert.match(card().text, /갈 길은 찾았습니다.*팔레트 자리를 조금 옮기/);
  assert.deepEqual(card().marks, ["pallet", "drop"]);
  // looked for anew: the wait counts from the way's own end
  s.state = real({ recognition: { approved: true, candidates: [], observe: null, registration: null } }, { check: { rev: 4, state: "checking", for_s: 21 } });
  await s.run(2);
  assert.match(card().title, /길을 찾고/);
});

test("a registered pallet and a stand not known yet, or no place to stand before it: the card names that, not the registration", async () => {
  for (const [over, said, marks] of [[{ still_serial: null }, /차가 선 자리를 확인/, undefined],
    [{ b_confirm: { pallet_id: "P1", register_serial: 2, refusal: "x" } }, /팔레트 앞에 설 자리/, ["pallet", "drop"]]]) {
    const s = truck(real(over));
    s.press();
    await s.run(15);
    const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true, now: s.now });
    assert.match(card.title, said);
    assert.deepEqual(card.marks, marks);
  }
});

test("an over-current while the pallet was read is told before the look that broke off", () => {
  const look = { recognition_handoff: { pallet_id: "P1" }, c_relook: { goes_on: true, state: "person", why: "stop_ended" } };
  const card = (st) => operateView({ st, hub: HUB, task: null, marks: MARKS, hasLease: true, now: 1 });
  assert.match(card(real(look)).title, /팔레트를 봐 주세요/);
  const st = real({ ...look, mode: "STOPPED", permit: { state: "LATCHED", reason: "mcu_fault" }, why: { clear: true, code: "mcu_fault", faults: ["OVERCURRENT_L"] } });
  assert.doesNotMatch(card(st).title, /팔레트를 봐 주세요/);
  assert.match(card(st).go.label, /풀고 시작/);
  // a STOP pressed while it waits for the person (truck 2026-12-28: the card stayed and nothing let the stop go)
  const stop = card(real({ ...look, mode: "STOPPED", permit: { state: "LATCHED", reason: "stop", start_rearms: false }, why: { clear: false, text: "정지: STOP 버튼", faults: [] } }));
  assert.deepEqual([stop.title, stop.go.label], ["STOP 을 눌러 멈췄습니다", "정지 풀고 시작"]);
  // the end of the approach before the look is no stop of anybody's
  const end = { ...look, mode: "STOPPED", permit: { state: "LATCHED", reason: "mission_end:approach_only_done", start_rearms: true } };
  assert.match(card(real(end)).title, /팔레트를 봐 주세요/);
});

test("a camera that did not come up, a place that cannot be, another map: the press ends and the card says which", async () => {
  const cases = [[real({}, { camera_missing: true }), /카메라가 켜지지/, "reopen"],
    [real({ recognition: { approved: true, candidates: [], registration: null } }, { check: { rev: 4, item: "drop", state: "bad", reason: "no_route_to_drop", move: [0.3, -0.2] } }), /내릴 곳을 옮겨야/, "start"],
    [real({ map: { pose: null, site_map: { map_id: "m2" } } }), /다른 지도/, undefined],
    [real({ restart_required: true }), /다시 켜야/, "reopen"]];
  for (const [state, title, act] of cases) {
    const s = truck(state);
    s.press();
    await s.run();
    assert.ok(!s.asked.includes("confirm"), s.asked.join());
    assert.equal(s.task.job, null);
    const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS });
    assert.match(card.title, title);
    assert.equal(card.go?.act, act);
  }
  const bad = operateView({ st: cases[1][0], hub: HUB, task: null, marks: MARKS });
  assert.match(bad.text, /오른쪽으로 30 cm, 아래쪽으로 20 cm/);
});

test("a stop is told in words, a fault of the board too, and one button goes on", () => {
  const at = (why, reason) => operateView({ st: real({ mode: "STOPPED", why, permit: { state: "LATCHED", reason, start_rearms: false } }), hub: HUB, task: null, marks: MARKS });
  const stop = at({ tone: "bad", text: "정지: STOP 버튼", faults: [], clear: false }, "stop");
  assert.deepEqual([stop.title, stop.go.label], ["STOP 을 눌러 멈췄습니다", "정지 풀고 시작"]);
  const over = at({ tone: "bad", text: "고장: …", faults: ["OVERCURRENT_L"], clear: true }, "mcu_fault");
  assert.match(over.title, /왼쪽 바퀴에 힘이/);
  assert.deepEqual([over.go.act, over.go.label], ["start", "정지 풀고 시작"]);
  assert.doesNotMatch(over.text, /운전하기/);
});

const HOLDS = { mode: "STOPPED", why: { tone: "bad", text: "고장: …", faults: ["OVERCURRENT_L"], clear: true }, permit: { state: "LATCHED", reason: "mcu_fault", start_rearms: false } };

test("the board's fault goes with the same press: let go, armed anew, and the job starts", async () => {
  const s = truck(real(HOLDS));
  assert.deepEqual(await s.run(), []); // never by itself
  s.press();
  assert.deepEqual(await s.run(), ["lease", "clear", "rearm", "confirm", "submit"]);
  assert.deepEqual(s.sent[1], { to: "truck", type: "fault_clear", fields: {} });
});

test("a fault that broke a job off: the forks' question stands under what happened, one press for both", async () => {
  const s = truck(real({ ...HOLDS, field_recovery: 3 }));
  const card = operateView({ st: s.state, hub: HUB, task: null, marks: MARKS });
  assert.match(card.title, /왼쪽 바퀴에 힘이/);
  assert.match(card.text, /실린 것이 없으면 누르세요/);
  assert.equal(card.go.act, "start_clear");
  s.press("start", { forksClear: true });
  assert.deepEqual((await s.run()).slice(0, 3), ["lease", "clear", "recovery"]);
});

test("a third clear that is taken goes on to the start", async () => {
  const s = truck(real(HOLDS));
  s.held = true;
  s.press();
  await s.run(3); // lease, clear, clear
  assert.deepEqual(s.asked, ["lease", "clear", "clear"]);
  s.held = false;
  const before = s.state;
  await s.run(1);
  s.task.observe(before, HUB); // a state made before the board had it
  assert.deepEqual((await s.run()).slice(3), ["clear", "rearm", "confirm", "submit"]);
});

test("a fault that came after the press is not the press's to clear", async () => {
  const s = truck(real({ mode: "STOPPED", standing: false, lease: { holder: ME }, permit: { state: "LATCHED", reason: "stop", start_rearms: false }, why: { tone: "bad", text: "정지: STOP 버튼", faults: [], clear: false } }));
  s.press();
  assert.deepEqual(await s.run(3), []);
  s.state = { ...s.state, ...HOLDS, standing: true, control_gen: s.state.control_gen + 1 };
  assert.deepEqual(await s.run(5), []);
  assert.equal(s.task.job, null);
});

test("a fault that comes back ends the press after three, and the card says it again", async () => {
  const s = truck(real(HOLDS));
  s.held = true;
  s.press();
  assert.deepEqual(await s.run(), ["lease", "clear", "clear", "clear"]);
  assert.equal(s.task.job, null);
  assert.match(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).title, /왼쪽 바퀴에 힘이/);
});

test("the pallet not read: put right, one press looks again and goes in", async () => {
  const s = truck(real({ mode: "STOPPED", permit: { state: "LATCHED", reason: "mission_end:approach_only_done", start_rearms: true }, lease: { holder: ME },
    recognition_handoff: { serial: 4 }, c_relook: { goes_on: true, state: "person", why: "relook_spent" } }));
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS });
  assert.deepEqual([card.go.act, card.side[0][0]], ["look", "blind"]);
  assert.match(card.text, /팔레트를 못 읽었습니다/);
  s.press("look");
  assert.deepEqual(await s.run(), ["rearm", "look"]);
  assert.deepEqual(s.sent[1].fields, { stage: "C", pallet_id: "P1", goes_on: true });
  assert.match(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).title, /보고 있습니다/);
});

test("a look refused for a moment is asked for again; one refused for good, or whose stand is gone, ends", async () => {
  const at = { recognition_handoff: { serial: 4 }, c_relook: { goes_on: true, state: "person", why: "submit:not_ready:slam:stale" }, lease: { holder: ME } };
  for (const why of ["not_still", "slam_stale", "recognition_busy"]) {
    let left = 3;
    const s = truck(real(at), { answer: (what) => (what === "look" && left-- > 0 ? { t: "reject", reason: why } : null) });
    s.press("look");
    assert.deepEqual(await s.run(), ["look", "look", "look", "look"]);
    assert.equal(s.task.job, null);
  }
  const no = truck(real(at), { answer: () => ({ t: "reject", reason: "parent_moved" }) });
  no.press("look");
  assert.deepEqual([await no.run(), no.task.job], [["look"], null]);
  const gone = truck(real(at), { answer: () => { gone.state = { ...gone.state, recognition_handoff: null }; return { t: "reject", reason: "not_still" }; } });
  gone.press("look");
  assert.deepEqual([await gone.run(), gone.task.job], [["look"], null]);
});

test("a stop in front of the pallet let go of: the start looks again and goes on, no way is registered from there", async () => {
  const at = { mode: "STOPPED", permit: { state: "LATCHED", reason: "layer_missing", start_rearms: false }, why: { clear: false, text: "정지" }, lease: { holder: ME },
    recognition_handoff: { serial: 4 }, c_relook: { goes_on: true, state: "person", why: "move_ended:real:layer_missing" } };
  const st = real(at);
  st.recognition = { ...st.recognition, registration: { ...st.recognition.registration, valid: false, why: "observed_again" } };
  const s = truck(st);
  assert.equal(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).go.act, "start");
  s.press();
  assert.deepEqual(await s.run(), ["rearm", "look"]);
  assert.equal(s.task.job, null);
});

test("go on is said of the stand it was pressed at: moved since, it is asked for again", async () => {
  const wait = (id, reason) => ({ id, left_s: null, reason, resume: false, loaded: false });
  const st = (w) => real({ mode: "AUTO", lease: { holder: ME }, mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null }, operator_wait: w });
  const pressed = async (next) => {
    let left = 1;
    const s = truck(st(wait(77, "link_lost")), { answer: () => { if (left-- <= 0) return null; s.state = st(next); return { t: "reject", reason: "stale_wait" }; } });
    s.press("resume");
    await s.run();
    return [s.sent.map((r) => r.fields.wait_id), s.task.job];
  };
  assert.deepEqual(await pressed(wait(78, "moved_in_silence")), [[77], null]);
  assert.deepEqual(await pressed(wait(78, "wheels_stand")), [[77], null]); // tried again since: the person looks at the wheels
  assert.deepEqual(await pressed(wait(78, "link_lost")), [[77, 78], null]); // stood all the while: the same press
});

test("on the way: the stage, a question only when the vehicle has one, and what nobody checked is told", () => {
  const on = (phase, more = {}) => real({ mission: { status: "running", mission_id: "M1", phase, end_reason: null }, ...more });
  const card = (st) => operateView({ st, hub: HUB, task: null, marks: MARKS });
  assert.equal(card(on("transport")).title, "내릴 곳으로 가고 있습니다");
  assert.equal(card(on("transport")).go, undefined);
  assert.match(card(on("transport", { self_checks: [{ kind: "lifted", how: "not_checked", mission_id: "M1" }] })).mid, /들렸는지는 확인하지 않았습니다/);
  assert.doesNotMatch(card(on("transport", { self_checks: [{ kind: "lifted", how: "not_checked", mission_id: "M0" }] })).mid, /확인하지 않았습니다/);
  const down = (c) => card(on("withdraw", { self_checks: [{ kind: "settled", mission_id: "M1", ...c }] })).mid;
  assert.match(down({ how: "not_felt" }), /느끼지 못했습니다/);
  assert.match(down({ how: "current_off", off_m: -0.072 }), /7 cm 아래에서 닿았습니다/);
  assert.match(down({ how: "current_off", off_m: 0.081, on_m: 0 }), /바닥보다 8 cm쯤 위에서/);
  assert.doesNotMatch(down({ how: "current" }), /닿/);
  const asks = on("lower", { operator_request: { kind: "settled", serial: 8 } });
  assert.deepEqual([card(asks).go.act, card(asks).side], ["yes", [["no", "아니오"]]]);
  assert.deepEqual(operateRequest("no", { st: asks }).fields, { kind: "settled", serial: 8, verdict: "reject" });
  const line = { goes_on: true, state: "going", why: "not_in_line", lines: [{ side_m: 0.05, yaw_deg: 3 }] };
  assert.match(card(real({ c_relook: line })).text, /반듯하게 서려고 다시 다가가는 중/);
  const before = { goes_on: true, state: "observing", shut: "opening_blocked", shut_s: 12.4 }; // something before the pallet: told after a while, the job stays
  assert.match(card(real({ c_relook: before })).text, /비켜나기를 기다리며 다시 보는 중, 12초째/);
  const told = card(real({ c_relook: { ...before, shut_s: 47.8, called: true } }));
  assert.equal(told.title, "팔레트 앞을 치워 주세요");
  assert.match(told.text, /47초째 .*스스로 이어서 들어갑니다. STOP/);
  assert.deepEqual([told.running, told.go], [true, undefined]);
  const way = (m) => ({ goes_on: true, state: "observing", shut: "way_taken", shut_step_m: m, shut_s: 12.4 }); // the look's own move
  assert.match(card(real({ c_relook: way(0.6) })).text, /앞으로 다가갈 길에 무엇이 있어 .*12초째/);
  assert.match(card(real({ c_relook: way(-0.1) })).text, /뒤로 물러날 길에 무엇이 있어/);
  assert.equal(card(real({ c_relook: { ...way(0.6), called: true } })).title, "차 앞을 치워 주세요");
  const behind = card(real({ c_relook: { ...way(-0.1), shut_s: 47.8, called: true } }));
  assert.equal(behind.title, "차 뒤를 치워 주세요");
  assert.match(behind.text, /47초째 .*스스로 이어 갑니다. STOP/);
  const near = { b_mission_warnings: ["b_reverse", "b_backs_off"] };
  assert.match(card(on("approach", near)).text, /팔레트가 가까워 먼저 조금 물러난 뒤/);
  assert.match(card(on("approach", { b_mission_warnings: ["b_backs_off", "b_reads_first"] })).text, /물러나 카메라로 본 뒤 길을 다시 찾습니다/);
  assert.match(card(real({ c_relook: { goes_on: true, state: "going", step: "way", why: "read_back" } })).text, /그 자리로 가는 길을 찾는 중/);
  assert.doesNotMatch(card(on("approach", { b_mission_warnings: ["b_reverse"] })).text, /물러난/);
  assert.doesNotMatch(card(on("transport", near)).text, /물러난/);
  const past = (mission_id) => ({ warnings: [{ kind: "platform_unseen_side", mission_id, platforms: ["board"] }] });
  assert.match(card(on("transport", past("M1"))).text, /재지 못한 변을 넉넉히 피하는 길이 없어 잰 크기만/); // said, nothing to press
  assert.equal(card(on("transport", past("M1"))).go, undefined);
  assert.doesNotMatch(card(on("transport", past("M0"))).text, /재지 못한/);
});

test("a place moved while its way was looked for is sent first: the old one's way starts nothing", async () => {
  const [x, y, deg] = MARKS.drop;
  const s = truck(real({ lease: { holder: ME } }), { job: { drop: [x + 0.2, y, deg] } });
  s.press();
  assert.equal((await s.run())[0], "place_drop"); // the state still holds the old place, its check ok
  const kept = truck(real({ lease: { holder: ME } }));
  kept.press();
  assert.equal((await kept.run())[0], "confirm");
});

test("a truck standing on its way says why, for how long and what helps", () => {
  const on = (more) => operateView({ st: real({ mission: { status: "running", mission_id: "M1", phase: "return_home", end_reason: null }, ...more }), hub: HUB, task: null, marks: MARKS });
  const blocked = on({ blocked_wait: { phase: "return_home", since_s: 1200.4, limit_s: null, tries: 7 } });
  assert.equal(blocked.title, "앞이 막혀 서 있습니다");
  assert.match(blocked.text, /1200초째 .*7번 찾았고 계속 찾습니다.*치우면 스스로 이어 갑니다/);
  assert.equal(blocked.go, undefined);
  const unseen = on({ blocked_wait: { phase: "transport", since_s: 8, limit_s: null, tries: 2, why: "unknown" } });
  assert.match(`${unseen.title} ${unseen.text}`, /아직 다 보지 못해.*8초째.*조금 움직여 다시 보고.*2번째/);
  assert.match(on({ blocked_wait: { phase: "approach", since_s: 22, limit_s: 60 } }).text, /60초가 되면 일을 멈춥니다/);
  const out = (why) => on({ blocked_wait: { phase: "extract", since_s: 8, limit_s: null, tries: 0, why } });
  assert.match(`${out("unknown").title} ${out("unknown").text}`, /포크를 빼는 길을 다 보지 못해.*8초째.*조금 더 빼 보고/);
  assert.match(`${out("occupied").title} ${out("occupied").text}`, /막혀.*치우면 스스로 이어서 뺍니다/);
  const asks = on({ blocked_wait: { phase: "extract", since_s: 12, why: "unknown" }, operator_request: { kind: "way_clear", serial: 3 } });
  assert.match(`${asks.title} ${asks.text}`, /차 뒤로 1 m 안에.*없나요\? .*\[예\]를 누르세요/);
  assert.equal(asks.go.act, "yes");
  const both = on({ operator_request: { kind: "way_clear", serial: 3 }, operator_wait: { reason: "moved_in_silence", left_s: null, resume: false, loaded: true } });
  assert.equal(both.go.act, "resume"); // the question comes back once the run goes on: until then nothing takes its answer
  assert.match(on({ covered_wait: { phase: "return_home", since_s: 8, sectors: [8] } }).title, /라이다/);
  assert.match(on({ plan_wait: { phase: "return_home", since_s: 3, detour: true, limit_s: 60 } }).title, /다른 길/);
  const long = on({ plan_wait: { phase: "return_home", since_s: 75, detour: true, limit_s: null } });
  assert.equal(long.title, "아직 길을 못 찾았습니다");
  assert.match(long.text, /75초째 .*계속 찾고/);
  const again = on({ plan_wait: { phase: "approach", since_s: 45, detour: true, limit_s: null, tries: 3 } });
  assert.match(again.text, /45초째 .*3번째이고, 자리를 조금 옮겨서/);
  const prepare = (since_s) => on({ mission: { status: "preparing", mission_id: "M1", phase: "idle", end_reason: null }, prepare_wait: { on: "plan", since_s, dropped: 0 } });
  assert.match(prepare(12.4).text, /12초째/);
  assert.equal(prepare(59).title, "길을 찾고 있습니다");
  const scans = on({ mission: { status: "preparing", mission_id: "M1", phase: "idle", end_reason: null }, prepare_wait: { on: "scans", since_s: 3, dropped: 0 } });
  assert.match(`${scans.title} ${scans.text}`, /라이다가 끊겨 기다립니다 .*3초째.*스스로 다시 갑니다/);
  const drive = on({ slow_hold: { why: "new_scans", since_s: 12.4, limit_s: null, rearming: true, in_window: 1 } });
  assert.match(`${drive.title} ${drive.text}`, /라이다가 끊겨 기다립니다 .*12초째.*스스로 다시 갑니다/);
  const pose = on({ slow_hold: { why: "new_pose", since_s: 14, limit_s: null, rearming: true, in_window: 1 } });
  assert.match(`${pose.title} ${pose.text}`, /위치를 다시 찾고 있습니다 .*14초째.*라이다는 돌아왔습니다.*스스로 다시 갑니다/);
  assert.equal(prepare(60).title, "아직 길을 못 찾았습니다");
  assert.match(prepare(60).text, /60초째 .*STOP 을 누르면 그만둡니다.*다른 자리/);
  for (const c of [prepare(12.4), long]) assert.match(c.text, /STOP 을 누르면 그만둡니다/);
  const shut = (no_way) => on({ mission: { status: "preparing", mission_id: "M1", phase: "idle", end_reason: null }, prepare_wait: { on: "way", since_s: 9, no_way: { since_s: 7.6, opened: false, at: null, ...no_way } } });
  assert.equal(shut({ at: [4.2, 1.1] }).title, "팔레트 앞이 막혀 있습니다");
  assert.match(shut({ opened: true }).text, /스스로 출발하니/);
  for (const c of [shut({ at: [4.2, 1.1] }), shut({ status: "approach:invalid_start" }), shut({})]) assert.match(c.text, /치우면 스스로 다시 갑니다. STOP 을 누르면 그만둡니다. 7초째/);
  // a narrow aisle (docs/plans/2026-12-31-narrow-aisle-approach.md): which search runs, the how manieth, and what else there is to do
  const first = on({ mission: { status: "preparing", mission_id: "M1", phase: "idle", end_reason: null }, prepare_wait: { on: "plan", since_s: 31, search: { narrow: true, long: false, n: 1 } } });
  assert.equal(first.title, "길을 찾고 있습니다");
  assert.match(first.text, /31초째.*통로가 좁아 여러 번 방향을 바꾸는 길.*1번째.*STOP 을 누르면 그만둡니다/);
  const narrow = (search, tries) => on({ mission: { status: "preparing", mission_id: "M1", phase: "idle", end_reason: null }, prepare_wait: { on: "way", since_s: 99, search, no_way: { since_s: 7.6, opened: false, at: null, status: "approach:ladder_stopped", tries, narrow: true } } });
  assert.equal(narrow({ narrow: true, long: true, n: 2 }, 1).title, "좁은 통로에서 길을 못 찾았습니다");
  assert.match(narrow({ narrow: true, long: true, n: 2 }, 1).text, /더 촘촘하게.*2번째.*몇 분.*'한 바퀴'/);
  assert.match(narrow(null, 2).text, /2번 찾았습니다.*'한 바퀴'/);
  for (const c of [first, narrow({ narrow: true, long: true, n: 2 }, 1), narrow(null, 2)]) assert.doesNotMatch(`${c.title} ${c.text}`, /undefined|NaN|null/);
  assert.equal(narrow(null, 2).side[0][0], "roundinstead");
  assert.deepEqual(shut({}).side, []);
  // the way there searched for again and again: said, with what else there is to do, and the job goes on
  const over = (more) => on({ mission: { status: "running", mission_id: "M1", phase: "approach", end_reason: null }, approach_again: { n: 5 }, ...more });
  for (const c of [over({}), over({ plan_wait: { phase: "approach", since_s: 45, detour: true, limit_s: null, tries: 3 } })]) {
    assert.match(`${c.title} ${c.text}`, /통로가 좁아.*5번째.*어긋나서.*계속 가 보지만.*'한 바퀴'/);
    assert.deepEqual(c.side, [["roundinstead", "멈추고 한 바퀴로 바꾸기"]]);
    assert.equal(c.running, true);
  }
  const shutToo = over({ blocked_wait: { phase: "approach", since_s: 22, limit_s: 60 } });
  assert.equal(shutToo.title, "앞이 막혀 서 있습니다"); // what a person can do at once comes first
  assert.equal(shutToo.side[0][0], "roundinstead");
  assert.equal(on({ plan_wait: { phase: "return_home", since_s: 3, detour: false } }).title, "처음 자리로 돌아오고 있습니다");
  // the stage's own way, asked for again and again from where it stands (the mock's aisle: five minutes, "옮기고 있습니다")
  const own = (since_s) => on({ live_search: { phase: "return_home", failed: 4, since_s } });
  assert.equal(own(3).title, "처음 자리로 돌아오고 있습니다");
  assert.match(own(8).title, /갈 길을 찾고 있습니다/);
  assert.match(own(80).title, /아직 길을 못 찾았습니다/);
  assert.match(own(80).text, /80초째/);
  assert.match(own(80).text, /스스로 이어 갑니다/);
});

test("a truck that came up to the pallet and lost its place there says why, and one press starts again", () => {
  const at = (why, start_rearms) => operateView({ hub: HUB, task: null, marks: MARKS, hasLease: true, now: 1, st: real({ mode: "STOPPED", why: null,
    permit: { state: "LATCHED", reason: "mission_end:approach_only_done", start_rearms }, mission: { status: "done", end_reason: "approach_only_done" },
    recognition_handoff: null, c_relook: { goes_on: true, state: "person", step: "stand", why } }) });
  for (const rearms of [true, false]) for (const [why, said] of [["odometry_broken", /바퀴 위치가 끊겼습니다/], ["relocalized", /위치를 다시 잡았습니다/], ["handoff_not_made", /다 섰는지/]]) {
    const card = at(why, rearms);
    assert.match(card.title, /팔레트 앞에서 멈췄습니다/);
    assert.match(card.text, said);
    assert.equal(card.go.act, "start");
  }
});

test("no code of the vehicle's reaches the card", () => {
  const odd = real({ mode: "STOPPED", why: { tone: "bad", text: "정지: x_unknown_code", faults: [], clear: false }, permit: { state: "LATCHED", reason: "x_unknown_code", start_rearms: false } });
  const person = real({ recognition_handoff: {}, c_relook: { goes_on: true, state: "person", why: "x_unknown_code" } });
  const place = real({ recognition: null }, { check: { rev: 4, state: "bad", reason: "x_unknown_code" } });
  for (const st of [odd, person, place]) assert.doesNotMatch(JSON.stringify(operateView({ st, hub: HUB, task: null, marks: MARKS })), /unknown_code/);
});

test("what cannot be done is told as the places are marked", () => {
  const on = [{ id: "a", x: 4, y: 3.1, deg: 0, deep: 1, wide: 1, high: 0.1 }];
  assert.deepEqual(limitsOf({ ...MARKS, platforms: [], hub: HUB }), []);
  assert.match(limitsOf({ ...MARKS, platforms: on, hub: HUB }).join(), /바닥에 있는 팔레트만/);
  assert.match(limitsOf({ pallet: MARKS.drop, drop: MARKS.pallet, platforms: on, hub: HUB }).join(), /바닥에만 내려놓/);
  const drop = (most) => limitsOf({ pallet: MARKS.drop, drop: MARKS.pallet, platforms: on, hub: HUB, most }).join();
  assert.equal(drop(0.162), "");
  assert.match(drop(0), /바닥에만 내려놓/);
  assert.match(drop(0.09), /높습니다. 9 cm 까지/);
  assert.match(limitsOf({ pallet: [4, 3, 90], drop: [4.1, 3.1, 40], hub: HUB }).join(), /겹칩니다/);
  assert.deepEqual(limitsOf({ pallet: [4, 3, 0], drop: [4, 3.5, 0], hub: HUB }), []);
  const reg = (registered) => limitsOf({ ...MARKS, hub: { survey: { drive_map: { map_id: "m1" }, registered } } }).join();
  assert.match(reg(null), /등록한 지도가 없습니다/);
  assert.match(reg({ map_id: "m2", pending: false }), /다른 지도/);
  assert.match(reg({ map_id: null, pending: true }), /등록하는 중/);
  assert.equal(reg(undefined), ""); // a hub that does not say
});

test("the vehicle's places come back as marks, the truck and the way as they are drawn", () => {
  const at = placesNow(real());
  at.pallet.forEach((v, i) => assert.ok(Math.abs(v - MARKS.pallet[i]) < 1e-9));
  assert.deepEqual(faceOf(centreOf([1, 2, -30], SIZE), SIZE).map((v) => Math.round(v * 1e6) / 1e6), [1, 2, -30]);
  assert.deepEqual(operateScene(real()), { truck: [1, 2, 0.5], path: [[0, 0], [1, 0]], stage: null });
  assert.deepEqual(operateScene(null), { truck: null, path: null, stage: null });
});

test("a place judged bad with a way to it is still tried, and told", async () => {
  const s = truck(real({}, { check: { rev: 4, item: "drop", state: "bad", reason: "pallet_in_way" } }));
  assert.match(operateView({ st: s.state, hub: HUB, task: null, marks: MARKS }).mid, /앞서 내려놓은 팔레트가/);
  s.press();
  assert.deepEqual(await s.run(), ["lease", "confirm", "submit"]);
});

test("a way that does not come is told after a while, and the places may be moved", async () => {
  const s = truck(real({ lease: { holder: ME }, recognition: { approved: true, candidates: [], registration: null } }));
  s.press();
  const at = (now) => operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true, now });
  assert.match(at(s.task.job.at + 1000).title, /찾고 있습니다/);
  assert.match(at(s.task.job.at + 60000).title, /아직 없습니다/);
  const looking = (for_s) => { s.state.placement.check = { rev: s.state.placement.rev, state: "checking", for_s }; return at(s.task.job.at + for_s * 1000); };
  // two minutes are the usual on the truck's computer: said so from the start, not called long (lead 2026-12-25)
  assert.match(looking(0).text, /^보통 30초 안에 찾습니다\. 찾으면 스스로 출발하니/);
  for (const t of [45, 59]) assert.match(`${looking(t).title}. ${looking(t).text}`, new RegExp(`^길을 찾고 있습니다\\. 보통 30초 안에 찾습니다\\. ${t}초째입니다\\. .*STOP 을 누르면 그만둡니다`));
  const long = looking(60); // it goes on until there is a way or none (lead 2026-12-25)
  assert.equal(`${long.title}. ${long.text}`, "아직 길을 못 찾았습니다. 60초째 찾고 있습니다. 다른 자리를 찍어도 됩니다. STOP 을 누르면 그만둡니다.");
  assert.deepEqual(long.marks, ["pallet", "drop"]);
});

test("the truck's place is never said to be the map's start but by a person", async () => {
  const s = truck(real({ lease: { holder: ME }, relocalize_generation: 5, relocalize_ready: null }));
  s.press();
  assert.deepEqual(await s.run(4), []);
  assert.equal(s.task.job, null);
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true });
  assert.deepEqual([card.go.act, card.go.label], ["start_here", "그 자리에 있음, 시작"]);
  assert.match(card.text, /지도에 그려진 자리에 있으면/);
  s.press("start", { here: true });
  assert.deepEqual((await s.run()).slice(0, 2), ["declare", "relocalize"]);
  assert.deepEqual(s.sent[0], { to: "truck", type: "relocalize_declare", fields: { generation: 5 } });
});

test("two places alike: the one a person picks starts the run anew, and the same press goes on to the mission", async () => {
  const spots = [[1, 2, 0.5], [4, 2, -2.6]];
  const s = truck(real({ relocalize_generation: 5, relocalize_ready: null, start_choice: { id: "c1", candidates: spots, why: "several_fit", said: false } }));
  s.after = real({ relocalize_generation: 1, relocalize_ready: true });
  s.press();
  assert.deepEqual(await s.run(4), []);
  assert.equal(s.task.job, null);
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true });
  assert.deepEqual(card.choice, spots);
  assert.match(card.text, /2곳과 비슷합니다/);
  const none = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true, elsewhere: true });
  assert.deepEqual([card.side.map(([act]) => act), none.choice], [["elsewhere", "reopen"], []]);
  const one = { ...s.state, start_choice: { ...s.state.start_choice, candidates: spots.slice(0, 1), why: "search_timeout" } };
  assert.match(operateView({ st: one, hub: HUB, task: null, marks: MARKS, hasLease: true }).text, /이곳과 비슷합니다/);
  const { id, places } = startPlaces(s.state);
  s.press("start", { pick: places[1], pickId: id });
  assert.deepEqual(await s.run(), ["lease", "start_place", "mode", "lease", "relocalize", "confirm", "submit"]);
  assert.deepEqual(s.sent[1], { to: "truck", type: "start_place", fields: { id: "c1", pose: spots[1] } });
  assert.equal(startPlaces(s.state), null);
});

test("the place comes before the forks' word: it starts the run anew, which asks for that word then", async () => {
  const s = truck(real({ field_recovery: 3, start_choice: { id: "c1", candidates: [], why: "no_fit", said: false } }));
  assert.deepEqual(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).choice, []);
  s.after = real({ field_recovery: 3 });
  s.press("start", { pick: [1, 2, 0], pickId: "c1" });
  assert.deepEqual(await s.run(), ["lease", "start_place", "mode"]);
  assert.equal(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).go.act, "start_clear");
});

test("a place that could not be written ends the press and is told; it is not asked for again and again", async () => {
  const s = truck(real({ lease: { holder: ME }, start_choice: { id: "c1", candidates: [], why: "no_fit", said: false } }), { answer: (w) => (w === "start_place" ? { t: "reject", reason: "start_place_not_written" } : null) });
  s.press("start", { pick: [1, 2, 0], pickId: "c1" });
  assert.deepEqual(await s.run(4), ["start_place"]);
  assert.equal(s.task.job, null);
  assert.match(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).text, /적지 못했습니다/);
});

test("a STOP pressed elsewhere before the run is started anew ends the press", async () => {
  let busy = true;
  const s = truck(real({ lease: { holder: ME }, start_choice: { id: "c1", candidates: [], why: "no_fit", said: false } }), { answer: (w) => (w === "mode" && busy ? { ok: false, why: "stale_epoch" } : null) });
  s.press("start", { pick: [1, 2, 0], pickId: "c1" });
  assert.deepEqual(await s.run(2), ["start_place", "mode"]);
  s.state = { ...s.state, mode: "STOPPED", control_gen: (s.state.control_gen ?? 0) + 1 };
  busy = false;
  assert.deepEqual(await s.run(4), ["start_place", "mode"]);
  assert.equal(s.task.job, null);
});

test("a pick of another run's places is asked for again; the mode this very press switched on may be started anew", async () => {
  const st = real({ lease: { holder: ME }, start_choice: { id: "c2", candidates: [], why: "no_fit", said: false } });
  const s = truck(st);
  s.press("start", { pick: [1, 2, 0], pickId: "c1" });
  assert.deepEqual(await s.run(4), []);
  assert.match(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true }).text, /찾지 못했습니다/);
  const cold = truck(null, { hub: { mode: "off", child: null, switching: null } });
  cold.after = st;
  cold.press("start", { pick: [1, 2, 0], pickId: "c2" });
  assert.deepEqual(await cold.run(2), ["mode", "start_place"]);
  cold.after = real({ lease: { holder: ME } });
  assert.deepEqual((await cold.run()).slice(2), ["mode", "confirm", "submit"]);
});

test("a person's word goes with one declaration: the truck moved, and it is asked for again", async () => {
  const s = truck(real({ lease: { holder: ME }, relocalize_generation: 5, relocalize_ready: null, relocalize: { state: "idle", generation: null, attempt: null } }));
  s.press("start", { here: true });
  s.declared = { relocalize: { state: "waiting", generation: 5, attempt: 1 } };
  assert.deepEqual(await s.run(3), ["declare"]);
  assert.notEqual(s.task.job, null);
  s.state = { ...s.state, relocalize: { state: "refused", reason: "relocalize_moved", generation: 5, attempt: 1 } };
  assert.deepEqual(await s.run(5), ["declare"]);
  assert.equal(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true }).go.act, "start_here");
});

test("the forks' word is asked for before the place's, and is not lost with it", async () => {
  const s = truck(real({ lease: { holder: ME }, field_recovery: 3, relocalize_ready: null }));
  assert.equal(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).go.act, "start_clear");
});

test("a truck its scans did not find on the map: told where to put it, nothing else blamed", async () => {
  const s = truck(real({ lease: { holder: ME }, manual_only: { reason: "not_localized" }, manual_only_blocking: true }));
  s.press();
  assert.deepEqual(await s.run(4), []);
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true });
  assert.equal(card.go.act, "reopen");
  assert.match(card.text, /지도 전체에서 찾습니다/);
});

test("a place still looked for is waited for, and told", async () => {
  const long = truck(real({ lease: { holder: ME }, relocalize_generation: 5, relocalize_ready: false, relocalize: { state: "refused", generation: 5 } }));
  long.press();
  assert.deepEqual(await long.run(3), []);
  assert.match(operateView({ st: long.state, hub: HUB, task: long.task, marks: MARKS, hasLease: true, now: long.task.job.at + 60000 }).text, /아직 찾지 못했습니다/);
});

test("the control is kept for the screen that had it: another one says where to press", async () => {
  const s = truck(real({ mode: "AUTO", mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null }, operator_wait: { id: 77, left_s: 8, reason: "link_lost", resume: false, loaded: true } }),
    { answer: (what) => (what === "lease" ? { t: "reject", reason: "lease_reserved" } : null) });
  s.press("resume");
  await s.run(1);
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS });
  assert.match(card.text, /처음 조종하던 화면에서/);
  assert.equal(card.go.act, "resume");
  assert.deepEqual(await s.run(8), ["lease"]); // asked once: it does not take the control over by itself later
  assert.equal(s.task.job, null);
});

test("a job that broke off with the pallet up says what to do with it", () => {
  const card = (phase) => operateView({ st: real({ field_recovery: 3, mission: { status: "aborted", mission_id: "M1", phase, end_reason: "x" } }), hub: HUB, task: null, marks: MARKS });
  assert.match(card("transport").title, /들고/);
  for (const phase of ["transport", "approach"]) assert.match(card(phase).text, /운전하기로 내려놓/);
});

test("a run without the camera does not tick off the look", () => {
  const mid = (place) => operateView({ st: real({ mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null } }, place), hub: HUB, task: null, marks: MARKS }).mid;
  assert.match(mid({}), /카메라로 팔레트 보기/);
  assert.doesNotMatch(mid({ pallet: { id: "P1", no_camera: true, pose: [0, 0, 0] } }), /카메라로 팔레트 보기/);
});

test("the page's connection broke on the way: the truck stands, and one press takes the control back and goes on", async () => {
  const s = truck(real({ mode: "AUTO", mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null }, operator_wait: { id: 77, left_s: null, reason: "loop_slow", resume: false, loaded: true } }));
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS });
  assert.deepEqual([card.go.act, card.go.label], ["resume", "이어 가기"]);
  assert.match(card.text, /팔레트를 들고 있습니다/);
  s.press("resume");
  assert.deepEqual(await s.run(), ["lease", "resume"]);
  assert.deepEqual(s.sent[1].fields, { mission_id: "M1", wait_id: 77 });
  assert.equal(operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS }).title, "내릴 곳으로 가고 있습니다");
  const mine = real({ mode: "AUTO", lease: { holder: ME }, mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null }, operator_wait: { id: 78, left_s: null, reason: "loop_slow", resume: false, loaded: true, client_id: ME } });
  assert.equal(operateView({ st: mine, hub: HUB, task: null, marks: MARKS, clientId: ME }).go.act, "resume"); // the control still held here
});

test("a job refused before the start says which way was missing", () => {
  const st = real({ mission: { status: "idle", mission_id: null, end_reason: "prepare:known:return_home:no_path" } });
  const v = operateView({ st, hub: HUB, task: null, marks: MARKS });
  assert.equal(v.go.act, "start");
  assert.match(v.mid, /처음 자리로 돌아오는 길이 없어 시작하지 못했습니다\. 그 길에 놓인 것을 치우거나/);
  const other = operateView({ st: real({ mission: { status: "idle", mission_id: null, end_reason: "prepare:known:blocked_by_pallet:P2:transport:no_path" } }), hub: HUB, task: null, marks: MARKS });
  assert.match(other.mid, /다른 팔레트가 길을 막아/);
  assert.doesNotMatch(operateView({ st: real({}), hub: HUB, task: null, marks: MARKS }).mid, /시작하지 못했습니다/);
});

test("the card says what the camera reads while the forks go in, and nothing where it reads nothing", () => {
  const going = (over) => operateView({ st: real({ mission: { status: "running", mission_id: "M1", phase: "insert", end_reason: null }, ...over }), hub: HUB, task: null, marks: MARKS, hasLease: true });
  assert.match(going({ insert_camera: { tip_m: -0.12, side_m: 0.006, gap_m: 0.039, yaw_deg: 0.4 } }).text, /팔레트 안 12 cm.*왼쪽으로 6 mm/);
  assert.match(going({ insert_camera: { tip_m: 0.04, side_m: -0.003, gap_m: 0.04, yaw_deg: 0 } }).text, /팔레트 앞 4 cm.*오른쪽으로 3 mm/);
  assert.match(going({ insert_camera: { tip_m: 0.04, side_m: -0.003, gap_m: 0.04, yaw_deg: 0, steers: true } }).text, /조향을 고치고 있습니다/);
  assert.match(going({ insert_camera: { tip_m: 0.04, side_m: -0.003, gap_m: 0.04, yaw_deg: 0, ends_gap_m: 0.0312 } }).text, /이대로 끝까지 가면 포크 옆에 31 mm 남습니다/);
  assert.equal(going({ insert_camera: null }).text, "");
  assert.equal(going({}).text, "");
});

test("a start whose walls are hidden by something new says so, with the same one press", () => {
  const st = real({ relocalize_generation: 3, relocalize_ready: null });
  const card = (more) => operateView({ st: { ...st, ...more }, hub: HUB, task: null, marks: MARKS });
  const [plain, hidden] = [card({}), card({ start_walls_hidden: true })];
  assert.match(hidden.text, /새 물건이 벽을 가려/);
  assert.doesNotMatch(plain.text, /새 물건/);
  assert.equal(hidden.go.act, "start_here");
  assert.deepEqual(hidden.go, plain.go);
});

test("a narrow aisle is told with the program's start, and one that runs the other way is started anew", async () => {
  const wide = { ...HUB, narrow_aisle: false }, narrow = { ...HUB, narrow_aisle: true };
  const seen = (s) => s.sent.filter((r) => r.type === "mode").map((r) => r.fields);
  const switched = (state, hub, job) => {
    let t = 10000, held = null, s = { state, hub };
    const sent = [], task = createOperateTask({ now: () => t });
    task.enter();
    task.press("start", s.state, { ...MARKS, ...job });
    return (async () => {
      for (let i = 0; i < 25; i += 1) {
        t += 2000;
        task.observe(s.state, s.hub);
        task.step(s.state, { hub: s.hub, hasLease: s.state.lease.holder === ME, doing: null }, (what, _f, j) => {
          const r = operateRequest(what, { job: j, st: s.state, targets: null });
          sent.push(r);
          if (r.type === "mode") {
            held = hubRequest("mode", { epoch: 1 }, r.fields).narrow_aisle; // as it goes over the wire
            s = { hub: { ...HUB, narrow_aisle: held }, state: real({ session_epoch: s.state.session_epoch + 1, control_gen: 0 }) };
          } else if (r.type === "lease") s.state = { ...s.state, lease: { holder: ME } };
          else if (r.type === "mission_submit") s.state = { ...s.state, mission: { status: "accepted", mission_id: "M1", phase: "planning", end_reason: null } };
          else if (r.type === "operator_start") s.state = { ...s.state, operator_start: true };
          return Promise.resolve({ t: "ack", ok: true });
        });
        await new Promise((ok) => { setImmediate(ok); });
      }
      return { sent, state: s.state };
    })();
  };
  const a = await switched(real(), wide, { narrow: true });
  assert.deepEqual(seen(a), [{ to: "operating", narrow_aisle: true }]);
  assert.equal(a.state.mission.mission_id, "M1");
  const b = await switched(real(), narrow, { narrow: false });
  assert.deepEqual(seen(b), [{ to: "operating", narrow_aisle: false }]);
  assert.equal(b.state.mission.mission_id, "M1");
  for (const [hub, job] of [[wide, { narrow: false }], [narrow, { narrow: true }], [HUB, { narrow: true }], [wide, {}]]) assert.deepEqual(seen(await switched(real(), hub, job)), []); // as it runs already, or a hub that does not say
});
test("a run that takes a minute to come up for an aisle keeps the press, and a STOP seen before it went still ends it", async () => {
  for (const stop of [false, true]) {
    let t = 10000, answer = null, s = real();
    const task = createOperateTask({ now: () => t });
    task.enter();
    task.press("start", s, { ...MARKS, narrow: true });
    const hub = { ...HUB, narrow_aisle: false };
    const step = () => { task.step(s, { hub, hasLease: false, doing: null }, (what, _f, j) => { operateRequest(what, { job: j, st: s }); return new Promise((ok) => { answer = ok; }); }); };
    task.observe(s, hub);
    step();
    if (stop) task.observe({ ...s, mode: "STOPPED", control_gen: s.control_gen + 1 }, hub);
    for (let i = 0; i < 12; i += 1) { t += 5000; step(); }
    assert.equal(task.job !== null, !stop);
    if (stop) continue;
    answer({ ok: true });
    await new Promise((ok) => { setImmediate(ok); });
    s = real({ session_epoch: s.session_epoch + 1, control_gen: 0 });
    task.observe(s, hub);
    assert.ok(task.job);
    assert.equal(task.job.program, null);
  }
});
test("where the truck is, picked, is said to the run that asked before it is started for the aisle", () => {
  const st = real({ start_choice: { id: "c1", candidates: [[1, 2, 0]], said: null } });
  const job = { kind: "start", ...MARKS, narrow: true, clears: 0, pick: [1, 2, 0], pickId: "c1" };
  const hub = { ...HUB, narrow_aisle: false };
  assert.equal(nextOfOperate({ job, st, hub, hasLease: true }), "start_place");
  st.start_choice.said = [1, 2, 0];
  assert.equal(nextOfOperate({ job, st, hub, hasLease: true }), "mode");
});

// docs/plans/2026-12-29-drop-place-moves.md
const loaded = (drop) => real({ mode: "AUTO", lease: { holder: ME }, mission: { status: "running", mission_id: "M1", phase: "transport", end_reason: null },
  live_search: { phase: "transport", failed: 3, since_s: 6.2, ...(drop ? { drop } : {}) } });
const OFFER = { move: [0, -0.2], pose: [6.1475, 0.8, 0], wall_m: 0.3 };
test("with the load on and no way into the drop the card says how near the wall is, and one press goes to the place that works", async () => {
  const s = truck(loaded(OFFER));
  const card = operateView({ st: s.state, hub: HUB, task: s.task, marks: MARKS, hasLease: true, live: true });
  assert.match(card.text, /벽까지 30 cm 라 놓을 수 없습니다\. 지도에서 아래쪽으로 20 cm 옮긴 자리는 됩니다\./);
  assert.deepEqual([card.go.act, card.go.moves], ["drop_there", true]);
  const gone = s.state;
  s.press("drop", { to: OFFER.pose });
  await s.run(1);
  assert.deepEqual(s.asked, ["move_drop"]);
  assert.deepEqual(s.sent[0], { to: "truck", type: "place", fields: { item: "drop", id: "D1", support: "floor", pose: OFFER.pose } });
  s.state = { ...gone, live_search: null };
  await s.run(3);
  assert.deepEqual([s.asked.length, s.task.job], [1, null]);
});
test("a press for a place no longer offered is over: another one, or none, is not driven to by it", async () => {
  for (const drop of [{ ...OFFER, pose: [6.1475, 0.6, 0] }, { move: null, pose: null, wall_m: 0.3 }]) {
    const s = truck(loaded(OFFER), { answer: () => ({ t: "reject", reason: "no_lease" }) });
    s.press("drop", { to: OFFER.pose });
    await s.run(1);
    assert.deepEqual(s.asked, ["move_drop"]);
    s.state = { ...s.state, live_search: loaded(drop).live_search };
    await s.run(10);
    assert.deepEqual([s.asked.length, s.task.job], [1, null]);
  }
});
test("no place near by, or something else than a wall, is said as it is", () => {
  const view = (drop) => operateView({ st: loaded(drop), hub: HUB, task: { job: null }, marks: MARKS, hasLease: true, live: true });
  const none = view({ move: null, pose: null, wall_m: 0.12 });
  assert.match(none.text, /벽까지 12 cm .*가까이에는 놓을 수 있는 자리가 없습니다/);
  assert.equal(none.go, undefined);
  assert.match(view({ ...OFFER, wall_m: 2.4 }).text, /둘레가 좁아/);
  assert.match(view(null).title, /길을 찾고/); // refused once or twice: as before
});
test("what the walls say to the drop stands on the card with a press that moves it, and the start stays", () => {
  const v = { st: real(), hub: HUB, task: { job: null }, marks: MARKS, hasLease: false };
  const card = operateView({ ...v, walls: { text: "내릴 곳이 벽까지 30 cm 라", to: [6, 0.8, 0] } });
  assert.match(card.mid, /벽까지 30 cm/);
  assert.deepEqual([card.go.act, card.side[0][0]], ["start", "drop_shift"]);
  assert.deepEqual(operateView(v).side, []);
  assert.deepEqual(operateView({ ...v, walls: { text: "x", to: null } }).side, []);
});

// ------------------------------------------------------------------ onto a platform
const high = (chosen_m, max_m = 0.162) => ({ drop_height: { chosen_m, max_m, off: null } });
test("the platform's height goes with the drop, and the floor's after it", () => {
  const job = { kind: "start", ...MARKS, camera: true };
  const asks = (chosen, h) => { const st = real({ lease: { holder: ME } }, high(chosen)); const what = nextOfOperate({ job: { ...job, high: h }, st, hub: HUB, hasLease: true }); return what === "place_drop" ? operateRequest(what, { job: { ...job, high: h }, st }).fields.surface_m : what; };
  assert.equal(asks(0, 0.12), 0.12);
  assert.equal(asks(0.12, 0), 0);
  assert.equal(asks(0.1, 0.12), 0.12);
  assert.equal(asks(0.12, 0.12), "confirm");
  assert.equal(asks(0, 0), "confirm");
  const old = real({ lease: { holder: ME } }); // a vehicle without heights: as before
  assert.equal(nextOfOperate({ job: { ...job, high: 0.12 }, st: old, hub: HUB, hasLease: true }), "confirm");
  assert.equal("surface_m" in operateRequest("place_drop", { job: { ...job, high: 0 }, st: old }).fields, false);
});

test("a drop the vehicle does not take is told, with the places to move", () => {
  const card = operateView({ st: real({ lease: { holder: ME } }, high(0)), hub: HUB, marks: MARKS, hasLease: true, clientId: ME, now: 10000, task: { job: { kind: "start", ...MARKS, high: 0.3, camera: true, at: 9000, wants: null }, refused: { step: "place_drop", why: "lift_plan:surface_too_high", from: 9500 } } });
  assert.match(card.title, /받지 않았습니다/);
  assert.match(card.text, /승강이 닿지 않는 높이/);
  assert.deepEqual(card.marks, ["pallet", "drop"]);
});

test("a pallet remembered on a platform is not waited for: the camera reads none there", () => {
  const st = real({ lease: { holder: ME }, recognition: { approved: true, registration: null } }, { pick_height: { chosen_m: 0, now_m: 0.12, max_m: 0.19 } });
  const card = operateView({ st, hub: HUB, marks: MARKS, hasLease: true, clientId: ME, now: 10000, task: { job: { kind: "start", ...MARKS, camera: true, at: 9000, wants: null }, refused: null } });
  assert.match(card.title, /플랫폼 위의 팔레트/);
  assert.deepEqual(card.side, [["blind", "카메라 없이 가기"]]);
});

test("a raise that ended short says how little is left over the platform", () => {
  const st = real({ mode: "AUTO", lease: { holder: ME }, mission: { status: "running", mission_id: "m1", phase: "lift", end_reason: null }, operator_request: { kind: "lifted", serial: 8, drop_room_m: 0.012 } });
  assert.match(operateView({ st, hub: HUB, live: true, marks: MARKS, hasLease: true, clientId: ME, now: 10000, task: { job: null, refused: null } }).text, /덜 올라왔습니다.*1\.2 cm/);
});
