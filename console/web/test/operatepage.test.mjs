import assert from "node:assert/strict";
import { test } from "node:test";
import { pageView } from "../js/cards.js";
import { createHands } from "../js/hands.js";
import { hubRequest } from "../js/hub.js";
import { createOperateTask } from "../js/operate.js";
import { byOperating, createOperateKeep, holdsJob, operatePicture, operatingNow, otherMap } from "../js/operatepage.js";

const HUB = { move_by: "operating", mode: "operating", child: { pid: 1, listening: true }, switching: null, failed: null, survey: { drive_map: { ready: true, map_id: "m1" }, registered: { map_id: "m1", pending: false } } };
const TELEOP = { ...HUB, mode: "teleop", teleop_variant: { kind: "drive" } };
const MARKS = { pallet: [4, 3, 90], drop: [6, 1, 0] };
const PLACE = { rev: 1, default_kind: "bundled", kinds: [{ id: "bundled", depth_m: 0.295, width_m: 0.455 }], supports: [{ id: "floor" }], check: { rev: 1, state: "ok", path: [[0, 0, 0], [1, 0, 0]] },
  pallet: { id: "P1", pose: [4, 3.1475, Math.PI / 2] }, drop: { id: "D1", pose: [6.1475, 1, 0] } };
const real = (over = {}) => ({ session_epoch: 7, control_gen: 1, mode: "PAUSED", permit: { state: "OFF", reason: null }, lease: { holder: null }, mission: { status: "idle", phase: null, end_reason: null }, why: null, self_checks: [],
  map: { pose: { x_m: 1, y_m: 2, yaw_rad: 0 }, site_map: { map_id: "m1" } }, placement: PLACE, ...over });
const runs = (phase) => real({ mode: "AUTO", permit: { state: "ON" }, mission: { status: "running", mission_id: "M1", phase, end_reason: null } });
const done = () => real({ mission: { status: "done", mission_id: "M1", phase: null, end_reason: "complete" }, placement: { ...PLACE, pallet: null } });

function screen({ hub = HUB, keep = createOperateKeep(), marks = MARKS, notes = [], st = null, press = false } = {}) {
  const task = createOperateTask({ now: () => 10000 });
  task.enter();
  if (press) task.press("start", null, { ...marks, program: () => false });
  const shown = keep.shown(hub);
  return pageView({ screen: "move", hands: createHands({ clientId: "me", now: () => 10000 }), st, hub, real: shown, link: { down: false, ever: true }, now: 10000, hasLease: false, clientId: "me",
    oper: { st: shown, live: Boolean(shown) && Boolean(hub.child), task, marks, anew: keep.anew, notes } });
}
const kept = (...states) => { const k = createOperateKeep(); for (const s of states) k.take(s); return k; };

test("the operating run's cards say so, from the marks to the end, and the picture follows", () => {
  const none = screen({ hub: TELEOP, marks: { pallet: null, drop: null } });
  assert.match(none.title, /팔레트가 있는 자리/);
  const ready = screen({ hub: TELEOP, notes: ["알림"] });
  assert.deepEqual([ready.go.act, ready.marks], ["start", ["pallet", "drop"]]);
  assert.match(ready.mid, /알림/);
  const k = kept(runs("transport"));
  const on = screen({ keep: k });
  assert.equal(on.running, true);
  for (const v of [none, ready, on, screen({ hub: TELEOP, press: true })]) assert.match(v.mid, /운용 모드로 옮깁니다/);
  const way = operatePicture(k.shown(HUB), { marks: { pallet: null, drop: null }, keep: k });
  assert.deepEqual([way.pallet, way.drop, way.load, way.path], [MARKS.pallet, MARKS.drop, true, null]); // the vehicle's places, on a page opened late
  k.take(done()); // the vehicle took the pallet off its map
  assert.equal(screen({ keep: k }).title, "다 옮겼습니다");
  assert.deepEqual([operatePicture(done(), { marks: MARKS, keep: k }).pallet, operatePicture(done(), { marks: MARKS, keep: k }).down], [MARKS.pallet, true]);
  const late = kept({ ...runs("return_home"), placement: { ...PLACE, pallet: null } }); // a page opened after it was put down
  const seen = operatePicture(late.shown(HUB), { marks: { pallet: null, drop: null }, keep: late });
  assert.deepEqual([seen.pallet, seen.down], [MARKS.drop, true]);
  assert.equal(operatePicture(runs("withdraw"), { marks: MARKS, keep: kept(runs("withdraw")) }).down, true);
  assert.equal(operatePicture(runs("approach"), { marks: MARKS, keep: kept(runs("approach")) }).down, false);
  const freed = { ...runs("lower"), placement: { ...PLACE, pallet: null } };
  assert.equal(operatePicture(freed, { marks: MARKS, keep: kept(runs("lower"), freed) }).down, true); // let go, still lowering
  assert.equal(operatePicture(runs("lower"), { marks: MARKS, keep: kept(runs("lower")) }).load, true);
  const none2 = { pallet: null, drop: null };
  assert.deepEqual(k.marks(none2), MARKS);
  assert.deepEqual(k.marks({ pallet: [1, 1, 0], drop: null }).pallet, [1, 1, 0]);
  k.ask();
  assert.equal(k.marks(none2), none2); // new places were asked for: never the old job again
  assert.match(screen({ keep: k }).title, /이대로 옮길까요/);
  assert.equal(operatePicture(done(), { marks: MARKS, keep: k }).down, false);
});

test("its program gone: the end of a job stays told, one broken off is told, and nothing of it once the truck is driven by hand", () => {
  const off = { ...HUB, child: null };
  assert.equal(screen({ hub: off, keep: kept(runs("transport"), done()) }).title, "다 옮겼습니다");
  const broke = screen({ hub: off, keep: kept(runs("transport")) });
  assert.match(broke.title, /꺼졌습니다/);
  assert.match(broke.text, /실려 있을 수/);
  assert.equal(broke.go.act, "anew");
  assert.match(screen({ hub: { ...off, failed: { step: "start" } }, keep: kept(runs("transport")) }).title, /켜지 못했습니다/);
  const again = kept(runs("transport"));
  again.ask();
  assert.equal(screen({ hub: off, keep: again }).go.act, "start");
  for (const hub of [TELEOP, { ...HUB, child: { pid: 2, listening: false } }, { ...HUB, switching: { to: "operating" } }]) assert.equal(kept(runs("lift")).shown(hub), null);
});

test("before the marks: no map, a map half made, another job", () => {
  assert.equal(screen({ hub: { ...TELEOP, survey: { drive_map: { ready: false } } } }).go.act, "map");
  assert.deepEqual(screen({ hub: TELEOP, st: { survey: { state: "started" } } }).side[0][0], "letmap");
  assert.match(screen({ hub: TELEOP, st: { goto: { goal: { handed: true } } } }).title, /찍은 곳으로/);
});

test("which state counts, and when the lease is kept", () => {
  assert.equal(byOperating({ move_by: "round" }), false);
  assert.equal(byOperating({}), false); // a hub before it
  assert.equal(operatingNow(TELEOP, real()), null);
  assert.equal(operatingNow({ ...HUB, child: null }, real()), null);
  assert.ok(operatingNow(HUB, real()));
  assert.equal(operatingNow(HUB, { t: "real_status" }), null);
  assert.deepEqual([null, real(), done(), runs("lower"), real({ c_relook: { goes_on: true, state: "going" } }), real({ c_relook: { goes_on: true, state: "person" }, recognition_handoff: {} })].map(holdsJob), [false, false, false, true, true, true]);
  assert.equal(hubRequest("move_by", { epoch: 3 }, { by: "operating" }).by, "operating");
  const away = { ...HUB, survey: { drive_map: { ready: true, map_id: "m2" } } };
  assert.deepEqual([otherMap(real(), HUB), otherMap(real(), away), otherMap(runs("transport"), away), otherMap(null, away)], [false, true, false, false]);
});

test("where the truck is, asked on the map: the places are drawn with the marks and nothing else is pressed for", () => {
  const spots = [[1, 2, 0.5], [4, 2, -2.6]];
  const asks = kept(real({ start_choice: { id: "c1", candidates: spots, why: "several_fit", said: false } }));
  const v = screen({ keep: asks });
  assert.deepEqual([v.choice, v.go, v.marks], [spots, undefined, undefined]);
  assert.match(v.mid, /운용 모드로 옮깁니다/);
  const drawn = operatePicture(asks.shown(HUB), { marks: MARKS, keep: asks, places: v.choice });
  assert.deepEqual([drawn.places, drawn.pallet], [spots, MARKS.pallet]);
  assert.deepEqual(screen({ keep: kept(real({ start_choice: { id: "c2", candidates: [], why: "no_fit", said: false } })) }).choice, []); // set down by hand
});

test("the control this very page held a moment ago is not another screen's", () => {
  const waits = (holder) => { const k = kept(real({ lease: { holder } })); return screen({ keep: k, press: true }).text; };
  assert.match(waits("other"), /다른 화면이 차를 몰고 있어/);
  assert.doesNotMatch(waits("me"), /다른 화면/);
});

test("the way the run is on is drawn while its job goes on, and no other", () => {
  const way = [[0, 0], [1, 0.1], [2, 0]];
  const drawn = (st) => operatePicture(st, { marks: MARKS, keep: kept(st) }).path;
  assert.deepEqual(drawn({ ...runs("approach"), path: way }), way);
  for (const st of [{ ...runs("lift"), path: null }, runs("approach"), { ...real(), path: way }]) assert.equal(drawn(st), null);
});

test("the next job is offered the pallet the vehicle put down, and the place it was picked up from (there and back)", () => {
  const k = kept(runs("transport"));
  assert.deepEqual(k.offers(HUB), { pallet: [], drop: [] });
  const put = (more = []) => ({ ...done(), placement: { ...PLACE, pallet: null, put_down: [...more, { id: "P1-2", pose: [6.1475, 1, 0], under: null }] } });
  k.take(put([{ id: "P1-1", pose: [2.1475, 5, 0], under: null }, { id: "P1-0", pose: [9, 9, 0], under: "drop" }]));
  k.ask();
  const near = ([x, y, d]) => [Math.round(x * 100) / 100, Math.round(y * 100) / 100, d];
  assert.deepEqual(k.offers(HUB).pallet.map(near), [[6, 1, 0], [2, 5, 0]]); // the newest first, one a drop was laid over is gone
  assert.deepEqual(k.offers(HUB).drop.map(near), [MARKS.pallet]);
  const none = { pallet: null, drop: null };
  const see = (marks) => pageView({ screen: "move", hands: createHands({ clientId: "me", now: () => 1 }), st: null, hub: HUB, real: put(), link: { down: false, ever: true }, now: 1, hasLease: false, clientId: "me",
    oper: { st: put(), live: true, task: createOperateTask({ now: () => 1 }), marks, anew: true, notes: [], offers: k.offers(HUB) } }).text;
  assert.match(see(none), /옮긴 팔레트/);
  assert.match(see({ pallet: [6, 1, 0], drop: null }), /지난번 자리/);
  k.take({ ...put(), placement: { ...PLACE, put_down: [] } }); // the pallet stands where it was: that place is not free
  assert.deepEqual(k.offers(HUB).drop, []);
  k.take({ ...put(), map: { site_map: { map_id: "another" } } });
  assert.equal(k.offers(HUB), null);
});
test("what stands before the pallet is marked while the job waits for it to be taken away", () => {
  const st = { ...runs("idle"), prepare_wait: { on: "way", since_s: 2, no_way: { at: [4.2, 1.1], since_s: 1 } } };
  assert.deepEqual(operatePicture(st, { marks: MARKS, keep: kept(st) }).shut, [4.2, 1.1]);
  assert.equal(operatePicture(runs("transport"), { marks: MARKS, keep: kept(st) }).shut, null);
});
test("the place that works for the load on the forks is drawn beside the drop it cannot get into", () => {
  const st = { ...runs("transport"), live_search: { phase: "transport", failed: 3, since_s: 6, drop: { move: [0, -0.2], pose: [6.1475, 0.8, 0], wall_m: 0.3 } } };
  const at = operatePicture(st, { marks: MARKS, keep: kept(st) });
  assert.deepEqual(at.offers, { what: "drop", places: [[6, 0.8, 0]], label: "놓을 수 있는 자리" });
  assert.equal(operatePicture(runs("transport"), { marks: MARKS, keep: kept(st) }).offers, null);
});
