import { overScan } from "../js/platforms.js";
import { goneWords } from "../js/goto.js";
import { test } from "node:test";
import assert from "node:assert/strict";
import { createHands, drivable, selfDriving } from "../js/hands.js";
import { pageView, placeNote } from "../js/cards.js";
import { BOX, createMarks, createRoundTask, doingWords, FRONT, frontFree, frontNotes, highNotes, nameUp, offerAt, offered, platformNote, roundOffers, served, setAside, tailM, unplaced, tookWords, wallNote, relives } from "../js/moves.js";
import { arrive, PARTS } from "../js/arrive.js";
import { awayM, classify, floorCells, ruleM } from "../js/pagemap.js";
import { driveLine } from "../js/profile.js";
import { createScanMap, driftOf, scanEnds } from "../js/scanmap.js";
import { createSurveyTask, newName, titleOf } from "../js/surveys.js";
import { createSpot, createSpotTask, goalOf, leftWords, spotView, watched } from "../js/spot.js";
import { batteryWords, createCountdown, driveWords, forkHeight, forkWords, inWords, onTheWay, readyIn, stopWords, waitWords } from "../js/words.js";

const ME = "me";

test("the forks' height is the camera's, by the drive time where it is said so, and the encoder's where there is one", () => {
  assert.equal(forkHeight(st()), "");
  assert.equal(forkHeight(st({ lift_m: null, fork: null })), "");
  assert.equal(forkHeight(st({ fork: { height_m: 0.104, source: "camera", camera_age_s: 0.4 } })), "약 10 cm");
  assert.equal(forkHeight(st({ fork: { height_m: 0.104, source: "time", camera_age_s: 9 } })), "약 10 cm (시간으로 셈)");
  assert.equal(forkHeight(st({ lift_estimate: { height_m: 0.02, source: "camera" } })), "약 2 cm"); // the operating run's own
  assert.equal(forkHeight(st({ lift_m: 0.2, fork: { height_m: 0.1, source: "camera" } })), "20 cm");
});
const HUB = { t: "hub_status", mode: "teleop", child: { mode: "teleop", listening: true }, switching: null, failed: null, last_exit: null };
const st = (over = {}) => ({ t: "state", mode: "PAUSED", armed: false, lease: { holder: null }, stopped_confirmed: true, teleop_allowed: true, why: null, ...over });

// a truck that takes every request: what the page asked for, in order, until the person can drive
function truck({ hub = HUB, state = st() } = {}) {
  let t = 10000;
  const h = createHands({ clientId: ME, now: () => t });
  const s = { hub, state, asked: [], lease: false };
  const take = { lease: () => { s.lease = true; s.state = st({ ...s.state, lease: { holder: ME } }); }, rearm: () => { s.state = st({ ...s.state, mode: "PAUSED", why: null }); },
    teleop: () => { s.state = st({ ...s.state, mode: "TELEOP" }); }, arm: () => { s.state = st({ ...s.state, armed: true }); },
    mode: () => { s.hub = { ...HUB }; }, clear: () => {} };
  s.run = async (n = 20, answer = null) => {
    for (let i = 0; i < n; i += 1) {
      t += 2000;
      h.observe(s.state, s.lease);
      h.step(s.state, { hasLease: s.lease, live: true, hub: s.hub }, (what) => {
        s.asked.push(what);
        const r = answer?.(what);
        if (r) return Promise.resolve(r);
        take[what]();
        return Promise.resolve({ t: "ack" });
      });
      await new Promise((r) => setImmediate(r));
    }
    return s.asked.splice(0);
  };
  s.pass = (ms) => { t += ms; };
  s.now = () => t;
  s.view = (over = {}) => pageView({ screen: "drive", hands: h, st: s.state, hub: s.hub, link: { down: false, ever: true }, now: t, hasLease: s.lease, clientId: ME, ...over });
  return Object.assign(s, { h });
}

test("one press goes to a truck that can be driven", async () => {
  const s = truck();
  s.h.enter(s.state);
  assert.deepEqual(await s.run(), ["lease", "teleop", "arm"]);
  assert.ok(drivable(s.state, s.lease));
  assert.equal(s.view().title, "직접 몰고 있습니다");
});

test("the hub's program is switched on first", async () => {
  const s = truck({ hub: { ...HUB, mode: "bench", child: { mode: "bench", listening: true } } });
  s.h.enter(s.state);
  assert.deepEqual(await s.run(), ["mode", "lease", "teleop", "arm"]);
});

test("a STOP stands until the press, and one press is enough", async () => {
  const s = truck();
  s.h.enter(s.state);
  await s.run();
  s.h.halt("stop");
  s.state = st({ mode: "STOPPED", lease: { holder: ME }, why: { tone: "stop", text: "정지: STOP 버튼(화면) — 다시 무장", faults: [] } });
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().title, "STOP 을 눌러 멈췄습니다");
  assert.equal(s.view().go.label, "이어 가기");
  s.h.enter(s.state);
  assert.deepEqual(await s.run(), ["rearm", "teleop", "arm"]);
});

const STOPPED = (gen, over = {}) => st({ mode: "STOPPED", control_gen: gen, lease: { holder: ME }, why: { tone: "stop", text: "정지: STOP 버튼(화면)", faults: [] }, ...over });

test("a second STOP, pressed while the press is lifting the first, stands", async () => {
  const s = truck({ state: STOPPED(4) });
  s.lease = true;
  s.h.enter(s.state);
  assert.deepEqual(await s.run(1, () => ({ t: "reject", reason: "stale_control" })), ["rearm"]);
  s.state = STOPPED(5);
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().go.label, "이어 가기");
  s.h.enter(s.state);
  assert.deepEqual(await s.run(), ["rearm", "teleop", "arm"]);
});

test("a lease that ends while stopped is no second STOP", async () => {
  const s = truck({ state: STOPPED(4, { lease: { holder: "round" } }) });
  s.h.enter(s.state);
  await s.run(2);
  s.state = STOPPED(5, { lease: { holder: null } });
  assert.deepEqual(await s.run(), ["lease", "rearm", "teleop", "arm"]);
});

test("taking over: the page's own STOP is lifted, another one right behind it is not", async () => {
  for (const [gen, goes] of [[5, true], [6, false]]) {
    const s = truck({ state: STOPPED(3, { mode: "AUTO", lease: { holder: "goto" } }) });
    let answer;
    s.h.enter(s.state, { stopSent: new Promise((r) => { answer = r; }) });
    s.h.observe(s.state, false); // still the state before it
    answer({ t: "ack" });
    await new Promise((r) => setTimeout(r));
    s.state = STOPPED(gen, { lease: { holder: null } });
    const did = await s.run(1);
    assert.equal(did.length > 0, goes, `${gen}: ${did}`);
  }
});

test("a STOP beside the page's own lease is a STOP; the page's own fault_clear is none", async () => {
  const s = truck({ state: STOPPED(5, { lease: { holder: null } }) });
  s.h.enter(s.state);
  await s.run(1);
  s.state = STOPPED(6);
  assert.deepEqual(await s.run(), []);
  const f = truck({ state: STOPPED(5, { why: { tone: "stop", text: "x", clear: true, faults: ["OVERCURRENT_L"] } }) });
  f.lease = true;
  f.h.enter(f.state);
  assert.deepEqual(await f.run(1), ["clear"]);
  f.state = STOPPED(6);
  assert.deepEqual(await f.run(), ["rearm", "teleop", "arm"]);
});

test("stop and drive: nothing before the STOP is answered, its own STOP is lifted, a later one is not", async () => {
  for (const again of [false, true]) {
    const s = truck({ state: st({ mode: "TELEOP", armed: true, control_gen: 3, lease: { holder: "goto" } }) });
    let answer;
    s.h.enter(s.state, { stopSent: new Promise((r) => { answer = r; }) });
    s.state = STOPPED(5, { lease: { holder: null } });
    assert.deepEqual(await s.run(3), []);
    answer({ t: "ack" });
    await new Promise((r) => setImmediate(r));
    assert.deepEqual(await s.run(1), ["lease"]);
    if (again) {
      await s.run(1, () => ({ t: "reject", reason: "stale_control" }));
      s.state = STOPPED(6);
    }
    assert.deepEqual(await s.run(), again ? [] : ["rearm", "teleop", "arm"]);
  }
});

test("15 s without a word while it gets ready: the press is over", async () => {
  const s = truck();
  s.h.enter(s.state);
  await s.run(1);
  s.pass(15000);
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().title, "연결이 돌아왔습니다");
});

test("the hub with no program: a press starts it, a start that failed is offered again", async () => {
  const off = { ...HUB, mode: "off", child: null, last_exit: { mode: "teleop", code: 0 } };
  const s = truck({ hub: off });
  s.h.enter(null);
  assert.deepEqual(await s.run(20, null), ["mode", "lease", "teleop", "arm"]);
  const f = truck({ hub: off });
  f.h.enter(null);
  assert.deepEqual(await f.run(3, () => ({ ok: true })), ["mode"]);
  f.hub = { ...off, mode: "teleop", failed: { step: "listen" } };
  await f.run(2);
  assert.equal(f.view({ st: null }).go.label, "다시 켜기");
});

test("the operating console by itself is no work going on", () => {
  const hub = { ...HUB, mode: "operating", child: { mode: "operating", listening: true } };
  assert.equal(selfDriving(null, hub, { mission: { status: "idle" } }), null);
  assert.equal(selfDriving(null, hub, { mission: { status: "running" } }), "operating");
});

test("the forks say why they do not move", () => {
  assert.equal(forkWords({ lift_dirs: [-1, 1] }), "");
  assert.match(forkWords({ lift_dirs: [], parts: { lift: "missing", lift_jog: { why: "lift_unmeasured", raise: { why: "drive_input" }, lower: { why: "drive_input" } } } }), /멈춰 있을 때만/);
  assert.match(forkWords({ lift_dirs: [], parts: { lift: "off", lift_jog: { why: "lift_off", raise: { why: "lift_off" } } } }), /꺼져 있습니다/);
});

test("a stop of the truck's own while driving is not lifted by the page", async () => {
  const s = truck();
  s.h.enter(s.state);
  await s.run();
  s.state = st({ mode: "STOPPED", lease: { holder: ME }, why: { tone: "stop", text: "x", faults: ["OVERCURRENT_L"] } });
  assert.deepEqual(await s.run(), []);
  assert.match(s.view().title, /왼쪽 바퀴/);
  assert.equal(s.view().go.label, "이어 가기");
});

test("a STOP pressed elsewhere while another drives is not lifted when the truck is free again", async () => {
  const s = truck({ state: st({ mode: "TELEOP", armed: true, lease: { holder: "other" } }) });
  s.h.enter(s.state);
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().title, "다른 화면에서 차를 몰고 있습니다");
  s.state = st({ mode: "STOPPED", why: { tone: "stop", text: "정지: STOP 버튼(화면)", faults: [] } });
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().go.label, "이어 가기");
});

test("the truck free again is taken without another press", async () => {
  const s = truck({ state: st({ mode: "TELEOP", armed: true, lease: { holder: "other" } }) });
  s.h.enter(s.state);
  await s.run();
  s.state = st();
  assert.deepEqual(await s.run(), ["lease", "teleop", "arm"]);
});

test("a cut: by itself when the truck says so, by one press when it was long", async () => {
  for (const [how, asked] of [["auto", ["lease", "teleop", "arm"]], ["press", []]]) {
    const s = truck();
    s.h.enter(s.state);
    await s.run();
    s.lease = false;
    s.state = st({ hand_back: { id: 1, client_id: ME, how } });
    assert.deepEqual(await s.run(), asked, how);
    if (how === "press") assert.equal(s.view().title, "연결이 돌아왔습니다");
  }
});

test("a window left: nothing is asked for until the press", async () => {
  const s = truck();
  s.h.enter(s.state);
  await s.run();
  s.h.halt("away");
  s.state = st({ ...s.state, armed: false });
  assert.deepEqual(await s.run(), []);
  assert.match(s.view().title, /다른 창/);
});

test("a stale answer is asked again and never shown", async () => {
  const s = truck();
  s.h.enter(s.state);
  let n = 0;
  const asked = await s.run(20, (what) => (what === "arm" && (n += 1) < 3 ? { t: "reject", reason: "stale_control" } : null));
  assert.deepEqual(asked, ["lease", "teleop", "arm", "arm", "arm"]);
  assert.equal(s.h.refused, null);
});

test("a code nobody wrote words for is never on the card", async () => {
  const s = truck();
  s.h.enter(s.state);
  await s.run(20, () => ({ t: "reject", reason: "weird_new_code", detail: "None" }));
  const v = s.view();
  assert.doesNotMatch(JSON.stringify(v), /weird|None|undefined|null초/);
  assert.equal(stopWords({ text: "정지: weird_code", faults: ["NEW_BIT"] }).title, "차가 스스로 멈췄습니다");
  assert.match(stopWords({ text: "정지: emergency_event — 다시 무장", faults: [] }).title, /STOP 을 눌렀거나/); // the operating run's: a STOP that came as it wrote
});

test("what the truck does by itself is stopped by a press that says so", () => {
  const s = truck({ hub: { ...HUB, round: { state: "running" } } });
  assert.equal(selfDriving(s.state, s.hub), "round");
  assert.equal(s.view().go.label, "멈추고 직접 몰기");
  assert.equal(selfDriving(st({ survey: { explorer: { state: "driving", waits: null } } }), HUB), "survey");
  assert.equal(selfDriving(st({ survey: { explorer: { state: "driving", waits: "person" } } }), HUB), null);
  assert.equal(selfDriving(st(), HUB), null);
});

test("no connection: STOP says it does not reach, the 10 s promise ends after 10 s", () => {
  const s = truck();
  s.h.enter(s.state);
  const at = (ms) => s.view({ link: { down: true, ever: true, since: s.now() - ms } });
  assert.match(at(2000).mid, /10초 안에/);
  assert.doesNotMatch(at(12000).mid, /10초 안에/);
  assert.equal(at(2000).far, "지금은 차에 닿지 않습니다");
});

test("the board's wait counts down; the battery only when it is measured", () => {
  assert.deepEqual(waitWords({ text: "무장 대기: 보드 시계 확인 중 6.2/18.0 s" }), { text: "", part: 6.2 / 18, left: 12 });
  assert.equal(waitWords({ text: "정지: x" }), null);
  assert.equal(batteryWords({ v: null, low_v: 11.1 }), null);
  assert.deepEqual(batteryWords({ v: 12.34, low_v: 11.1 }), { low: false, text: "12.3 V" });
  assert.deepEqual(batteryWords({ v: 11.0, low_v: 11.1 }), { low: true, text: "11.0 V 충전하세요" });
  assert.equal(batteryWords({ v: 11.2, low_v: 11.1 }, true).low, true);
});

test("the growing map: floor along a beam, a wall at its end, a wall no scan sees again fades", () => {
  const m = createScanMap({ size: 200 });
  const head = { pose: { x_m: 0, y_m: 0, yaw_rad: Math.PI / 2 }, angle_min_rad: 0, angle_increment_rad: 0.1 };
  m.add(head, [2.02, NaN]);
  assert.equal(m.at(0.01, 1), "floor");
  assert.equal(m.at(0.01, 2.02), "wall");
  assert.equal(m.at(1, 1), "unseen");
  for (let i = 0; i < 20; i += 1) m.add(head, [3.02]);
  assert.equal(m.at(0.01, 2.02), "floor");
  assert.equal(m.at(0.01, 3.02), "wall");
  // the second wall is not in the way of any beam: it goes with time
  const n = createScanMap({ size: 200, keepS: 10 });
  const picture = (w, h) => ({ getContext: () => ({ createImageData: () => ({ data: new Uint8ClampedArray(w * h * 4) }), putImageData: () => {} }) });
  n.add(head, [3.02], 0);
  n.add(head, [2.02], 5);
  n.image(picture, [1, 1, 1], [2, 2, 2]);
  assert.equal(n.at(0.01, 3.02), "wall");
  n.add(head, [2.02], 25);
  n.image(picture, [1, 1, 1], [2, 2, 2]);
  assert.equal(n.at(0.01, 3.02), "unseen");
  assert.equal(n.at(0.01, 2.02), "wall");
  assert.deepEqual([235, 170, 70, 0].map(classify), ["wall", "erased", "floor", "unseen"]);
});

test("the growing map keeps one of each wall while the wheels turn away by 6 degrees a metre", () => {
  // a room 12 x 9 m with a block in it, seen from the truck's true place; the wheels say another
  const walls = [[-4, -3, 8, -3], [8, -3, 8, 6], [8, 6, -4, 6], [-4, 6, -4, -3], [6, 6, 6, 5], [6, 5, 7, 5], [7, 5, 7, 6]];
  const N = 720;
  const cast = (x, y, yaw) => Float32Array.from({ length: N }, (_, k) => {
    const a = yaw + (k * 2 * Math.PI) / N;
    let r = 20;
    for (const [x1, y1, x2, y2] of walls) {
      const [dx, dy, ex, ey] = [Math.cos(a), Math.sin(a), x2 - x1, y2 - y1];
      const d = dx * ey - dy * ex;
      if (Math.abs(d) < 1e-9) continue;
      const [t, u] = [((x1 - x) * ey - (y1 - y) * ex) / d, ((x1 - x) * dy - (y1 - y) * dx) / d];
      if (t > 0 && u >= 0 && u <= 1) r = Math.min(r, t);
    }
    return r;
  });
  const m = createScanMap();
  let [x, y, yaw] = [0, 0, 0];
  let [ox, oy, oyaw] = [0, 0, 0];
  let worst = 0;
  for (let i = 0; i < 400; i += 1) { // 24 m round and round, ahead and back
    const ds = i % 100 < 60 ? 0.06 : -0.06;
    const k = i % 200 < 100 ? 0.8 : -0.5;
    x += ds * Math.cos(yaw); y += ds * Math.sin(yaw); yaw += ds * k;
    ox += 1.05 * ds * Math.cos(oyaw); oy += 1.05 * ds * Math.sin(oyaw); oyaw += ds * k + Math.abs(ds) * 0.105;
    assert.ok(m.add({ pose: { x_m: ox, y_m: oy, yaw_rad: oyaw }, angle_min_rad: 0, angle_increment_rad: (2 * Math.PI) / N }, cast(x, y, yaw), i * 0.2), `scan ${i}`);
    const p = m.place([ox, oy, oyaw]);
    worst = Math.max(worst, Math.hypot(p[0] - x, p[1] - y), Math.abs(p[2] - yaw));
  }
  assert.ok(oyaw - yaw > 2, "the wheels are far off by now");
  assert.ok(worst < 0.12, `off by ${worst}`);
  assert.equal(m.at(-4.4, 0), "unseen"); // nothing outside the room
  // another room at once: not laid on this one, and begun again when it stays
  const other = Float32Array.from({ length: N }, (_, k) => 1.2 + 0.4 * Math.sin(k / 9));
  const head = { pose: { x_m: ox, y_m: oy, yaw_rad: oyaw }, angle_min_rad: 0, angle_increment_rad: (2 * Math.PI) / N };
  assert.equal(m.add(head, other, 81), false);
  const none = new Float32Array(N).fill(NaN);
  assert.equal(m.add(head, none, 85), false); // no end at all: no proof of a place
  assert.equal(m.add(head, other, 90), true);
  assert.deepEqual(m.fix, [0, 0, 0]);
  // carried off the picture: a new one there
  const far = { ...head, pose: { x_m: ox + 60, y_m: oy, yaw_rad: 0 } };
  assert.equal(m.add(far, other, 91), true);
  assert.equal(m.empty, false);
  assert.equal(m.at(ox + 60.5, oy), "floor");
});

test("a scan taken while the truck turns is straightened: its ends lie on the wall", () => {
  // walls at x = +-3 and y = +-3; the scanner turns 1 rad/s and goes 0.8 m/s during its 0.1 s sweep
  const N = 720;
  const ranges = Float32Array.from({ length: N }, (_, k) => {
    const [x, a] = [0.08 * (k / N), 0.1 * (k / N) + (k * 2 * Math.PI) / N];
    const [c, s] = [Math.cos(a), Math.sin(a)];
    return Math.min(c > 0 ? (3 - x) / c : c < 0 ? (-3 - x) / c : 99, s > 0 ? 3 / s : s < 0 ? -3 / s : 99);
  });
  const head = { angle_min_rad: 0, angle_increment_rad: (2 * Math.PI) / N };
  const drift = driftOf([-0.16, 0, -0.2], 0, [0, 0, 0], 0.2);
  assert.ok(Math.abs(drift[2] - 0.1) < 1e-9 && Math.abs(drift[0] - 0.08) < 0.01);
  const worst = (d) => {
    const p = scanEnds(head, ranges, [0, 0, 0], d);
    let w = 0;
    for (let i = 0; i < p.length; i += 2) w = Math.max(w, Math.abs(Math.max(Math.abs(p[i]), Math.abs(p[i + 1])) - 3));
    return w;
  };
  assert.ok(worst(drift) < 0.03, `${worst(drift)}`);
  assert.ok(worst([0, 0, 0]) > 0.2);
});

// ------------------------------------------------------------------ moving a pallet
const DRIVE = { ...HUB, teleop_variant: { kind: "drive" }, survey: { drive_map: { ready: true } } };
const STAGES = ["ready", "goto", "in", "lift", "carry", "down", "home"];
const round = (over = {}) => ({ state: "idle", stage: null, step: null, steps: 7, stages: STAGES, done: [], carrying: false, wait: null, wait_code: null, why: null, why_code: null,
  can: { start: true, next: false, stop: false }, pallet: null, drop: null, home: null, ...over });
const RUNS = round({ state: "running", stage: "carry", step: 5, done: STAGES.slice(0, 4), carrying: true, can: { start: false, next: false, stop: true }, pallet: [4, -1, 0], drop: [7, 0, 20] });
const ENDED = (why_code, over = {}) => ({ ...RUNS, state: "stopped", why_code, can: { start: true, next: true, stop: false }, ...over });

test("the steps at a platform are listed from the beginning, before the round has them", () => {
  const at = (r, high) => { const m = mover({ hub: { ...DRIVE, round: { ...RUNS, carrying: false, ...r } } }); return (m.view({ high }).mid.match(/<li[^>]*>[^<]*/g) ?? []).map((x) => x.replace(/<li class="(\w*)"[^>]*>/, "$1 ")); };
  const early = at({ stage: "goto", step: 2, done: ["ready"] }, true);
  assert.equal(early.length, 9);
  assert.deepEqual(early.slice(0, 3), ["done 포크와 바퀴 확인하기", "now 팔레트 앞으로 가기", " 포크 올리기"]);
  assert.equal(at({ stage: "goto", step: 2, done: ["ready"] }, false).length, 7);
  assert.equal(at({ stage: "in", step: 3, done: ["ready", "goto"] }, true).length, 7); // it went in from the floor: as the round says
});
test("a place on a platform says what cannot be done there, and nothing when all can", () => {
  const on = (h, most) => ({ on: h, most });
  assert.deepEqual(highNotes({ pallet: on(null, null), drop: on(null, null) }), []);
  assert.match(highNotes({ pallet: on(0.12, null), drop: on(null, null) }).join(), /바닥에 있는 팔레트만 집습니다/);
  assert.deepEqual(highNotes({ pallet: on(0.12, 0.199), drop: on(null, null) }), []);
  assert.match(highNotes({ pallet: on(0.25, 0.199), drop: on(0.12, null) }).join(), /19 cm 까지 집을.*바닥에만 내려놓습니다/);
  assert.deepEqual(highNotes(null), []);
});
// floor from x = 0 to 6 and y = -3 to 3, but ``block``
const floor = (block = () => false) => ({ step: 0.05, free: (x, y) => x > 0 && x < 6 && Math.abs(y) < 3 && !block(x, y) });
const post = (px, py) => floor((x, y) => Math.hypot(x - px, y - py) < 0.05);
test("a drop that leaves too little floor before the pallet to come for it again says how much more, and keeps nobody", () => {
  const near = (g, at) => frontNotes(g, at, FRONT.near).join();
  assert.equal(near(floor(), [2.6, 0, 0]), ""); // the truck comes from x = 0
  assert.match(near(floor(), [2.25, 0, 0]), /내릴 수 있지만, 다시 집으려면 팔레트 앞이 0\.[23] m 더/);
  assert.match(near(floor(), [1.45, 0, 0]), /못 내릴 수 있습니다.* 1\.[01] m 더/);
  assert.equal(near(floor(), [1.45, 0, 180]), ""); // the other way round there is room
  assert.match(near(floor(), [3, -0.9, 90]), /팔레트 앞이/);
  assert.ok(Math.abs(frontFree(post(2, 0.35), [4, 0, 0], FRONT.near) - 1.95) < 0.06); // beside the way in, and in the truck's
  assert.equal(frontFree(post(2, 0.6), [4, 0, 0], FRONT.near), 2.45); // clear of it
  assert.equal(near(floor((x) => Math.abs(x - 4) < 0.06), [4, 0, 0]), ""); // the pallet itself, seen when the map was made
  assert.deepEqual([frontNotes(null, [0, 0, 0], FRONT.near), frontNotes(floor(), null, FRONT.near)], [[], []]);
  const m = mover();
  m.marks.set("pallet", [4, 0, 0]), m.marks.set("drop", [2.25, 0, 0]);
  const card = m.view({ front: frontNotes(floor(), m.marks.drop, FRONT.near) });
  assert.match(card.mid, /다시 집으려면/);
  assert.equal(card.go.act, "start");
});
test("the round asks for a wider lane than the operating run, and may stand a little aside in it", () => {
  const lane = floor((x, y) => Math.abs(y) > 0.5);
  assert.deepEqual(frontNotes(lane, [4, 0, 0], FRONT.near), []);
  assert.match(frontNotes(lane, [4, 0, 0], FRONT.round).join(), /못 내릴 수 있습니다/);
  assert.deepEqual(frontNotes(post(2, 0.45), [4, 0, 0], FRONT.round), []); // one thing on one side: past it
  assert.deepEqual(frontNotes(floor(), [2.4, 0, 0], FRONT.round), []);
  for (let x = 1; x < 2.6; x += 0.01) for (const n of [FRONT.near, FRONT.round]) assert.doesNotMatch(frontNotes(floor(), [x, 0, 0], n).join(), / 0\.0 m/);
  assert.deepEqual([null, { on: null, most: null }, { on: 0.1, most: null }, { on: 0.1, most: 0.19 }, { on: 0.2, most: 0.19 }].map(served), [false, true, false, true, false]);
});
test("a drop so near a platform that the round moves it says by how much as it is marked", () => {
  // the board of 2026-12-29 and the drop beside it: survey/goto.py snap_goal moves these three by 8, 4 and 0 cm (tests/unit/survey/test_goto.py)
  const board = { id: "b", x: 2.8214, y: 0.2097, deg: 11, deep: 0.94, wide: 0.8, high: 0.03 };
  const drop = (y) => { const [d, w] = [1.015, (-2.5 * Math.PI) / 180]; return [1.466 + d * Math.cos(w), y + d * Math.sin(w), -2.5]; };
  assert.match(platformNote([board], drop(-0.7157), BOX).join(), /플랫폼.* 8 cm 옮겨 놓습니다/);
  assert.match(platformNote([board], drop(-0.7557), BOX).join(), / 4 cm 옮겨/);
  assert.deepEqual(platformNote([board], drop(-0.95), BOX), []);
  assert.deepEqual([platformNote([], drop(-0.7), BOX), platformNote([board], null, BOX)], [[], []]);
  assert.deepEqual(platformNote([board], [2.41, 0.13, 11], BOX), []); // on it: gone in over its edge
  const far = drop(-0.95), long = { ...board, x: far[0] + 1.3, y: far[1], deg: -2.5, unseen: ["front"] }; // may come nearer than it is drawn
  assert.match(platformNote([long], far, BOX).join(), /옮겨 놓습니다|못 내릴/);
});
test("floor beside an erased cell is taken for erased: every other one of such a place is drawn as floor", () => {
  const row = (s) => [...s].flatMap((c) => [0, 0, 0, { f: 70, e: 170, w: 235, u: 0 }[c]]);
  assert.deepEqual([...floorCells([...row("ffffff"), ...row("ffefef"), ...row("ffffuw")], 6, 3)], [1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0]);
});
test("a step cut with nothing to tell how far it got: what the person does first, whatever else has stopped the truck", () => {
  for (const [why, says] of [["들다가 끊겼는데 얼마나 올라갔는지 기록이 없음", /다시 놓일 때까지 포크를 내린/], ["내리다가 끊겼는데 얼마나 내려왔는지 기록이 없음", /10 cm 쯤 뜨게/],
    ["팔레트를 실은 뒤 차가 얼마나 움직였는지 모름", /곧게 물러나고/], ["플랫폼 위로 얼마나 들어갔는지 모름", /곧게 몰아 맞춘/]]) {
    const hub = { ...DRIVE, round: ENDED("by_hand", { why }) };
    for (const state of [st(), { ...st(), mode: "STOPPED", why: { code: "stop" } }]) {
      const v = mover({ hub, state }).view();
      assert.match(v.text, says);
      assert.doesNotMatch(v.text, /이어 가면/);
      assert.equal(v.go.act, "goon");
    }
    const two = { ...st(), goto: { localize: { candidates: [[0, 0, 0], [1, 1, 0]] } } };
    assert.match(mover({ hub, state: two }).view().text, says); // where it is, is asked once it goes on
  }
  const high = (why) => mover({ hub: { ...DRIVE, round: ENDED("too_high", { why }) } }).view();
  assert.deepEqual(high("내릴 플랫폼의 면 21 cm 는 … 너무 가까워 못 놓음").marks, ["drop"]); // it can be dragged elsewhere
  assert.match(high("내릴 플랫폼의 면 21 cm 는 … 너무 가까워 못 놓음").title, /내릴 곳의 플랫폼이/);
  assert.equal(high("플랫폼 면 21 cm 는 … 너무 가까워 못 집음").marks, null);
  assert.match(high("플랫폼 면 21 cm 는 … 너무 가까워 못 집음").title, /집지 못합니다/);
  const out = mover({ hub: { ...DRIVE, round: ENDED("put_outside", { why: "팔레트가 플랫폼 밖으로 7 cm 나갑니다. 그대로 내릴까요?" }) } }).view();
  assert.match(out.title, /밖으로 7 cm 나갑니다/);
  assert.match(out.text, /^그대로 내리려면/);
  for (const m of [null, "STOPPED"]) { // a hand-drawn one the camera does not see: put down all the same, or measured anew
    const v = mover({ hub: { ...DRIVE, round: ENDED("platform_unsure", { why: "손으로 그린 플랫폼이 카메라에 안 보임 — 그린 자리에 내리면 …" }) }, ...(m ? { state: st({ mode: m, why: "operator_stop" }) } : {}) }).view();
    assert.match(v.text, /떨어질 수 있습니다/);
    assert.deepEqual([v.go.label, v.go.act, ...v.side.map((b) => b[0]), ...v.marks], ["그린 자리에 놓기", "goon", "resee", "anew", "drop"]);
  }
  assert.match(mover({ hub: { ...DRIVE, round: ENDED("by_hand", { why: "새 문장" }) } }).view().title, /하던 일이 멈췄습니다/);
});

test("a pallet on a platform has two steps more, each with its words", () => {
  const high = ["ready", "goto", "raise", "in", "lift", "clear", "carry", "down", "home"];
  for (const [stage, step, says, goes] of [["raise", 3, /플랫폼 높이로 올리고/, /플랫폼 높이로 올립니다/], ["clear", 6, /플랫폼에서 물러나고/, /플랫폼에서 물러납니다/]]) {
    const r = { stage, step, steps: 9, stages: high, done: high.slice(0, step - 1), carrying: step > 5 };
    const v = mover({ hub: { ...DRIVE, round: { ...RUNS, ...r } } }).view();
    assert.match(v.title, says);
    assert.equal((v.mid.match(/<li/g) ?? []).length, 9);
    assert.doesNotMatch(v.mid, /<li[^>]*><\/li>/); // a step without a name
    assert.match(mover({ hub: { ...DRIVE, round: ENDED("too_high", r) } }).view().text, goes);
  }
});

function mover({ hub = { ...DRIVE, round: round() }, state = st() } = {}) {
  let t = 10000;
  const s = { hub, state, lease: false, asked: [], sent: {}, task: createRoundTask({ now: () => t }), marks: createMarks(), anew: false, watched: false };
  const take = { mode: () => { s.hub = { ...DRIVE, round: round() }; }, lease: () => { s.lease = true; s.state = { ...s.state, lease: { holder: ME } }; },
    rearm: () => { s.state = { ...s.state, mode: "PAUSED", why: null }; }, clear: () => { s.state = { ...s.state, control_gen: s.state.control_gen + 1, why: null }; }, place: () => {},
    release: () => { s.lease = false; s.state = { ...s.state, lease: { holder: null } }; }, start: () => { s.hub = { ...s.hub, round: RUNS }; }, next: () => { s.hub = { ...s.hub, round: RUNS }; } };
  s.run = async (n = 15, answer = null) => {
    for (let i = 0; i < n; i += 1) {
      t += 2000;
      s.task.observe(s.state, s.hub);
      s.task.step(s.state, { hub: s.hub, hasLease: s.lease, doing: null }, (what, f) => {
        s.asked.push(what);
        s.sent[what] = f;
        const r = answer?.(what);
        if (r) return Promise.resolve(r);
        take[what]();
        return Promise.resolve({ t: "ack", ok: true });
      });
      await new Promise((r) => setImmediate(r));
    }
    return s.asked.splice(0);
  };
  s.pass = (ms) => { t += ms; };
  s.view = (more = {}) => pageView({ screen: "move", hands: createHands({ clientId: ME, now: () => t }), st: s.state, hub: s.hub, link: { down: false, ever: true }, now: t, hasLease: s.lease, clientId: ME,
    move: { task: s.task, marks: s.marks, placed: true, watched: s.watched, anew: s.anew, ...more } });
  return s;
}
const mark = (m, a, b, over = {}) => { const took = m.down(a, { scale: 70, ...over }); if (b) m.move(b, 70); m.up(); return took; };

test("four presses: the screen, the pallet, where to, start", async () => {
  const s = mover({ hub: { ...HUB, survey: DRIVE.survey, teleop_variant: null, round: round() } });
  s.task.enter();
  assert.deepEqual(await s.run(), ["mode"]); // the drive over the map, by itself
  assert.equal(s.view().title, "팔레트가 있는 자리를 누르세요");
  mark(s.marks, [4, -1], [5, -1]);
  assert.equal(s.view().title, "내릴 곳을 누르세요");
  mark(s.marks, [7, 0], [7, 1]);
  assert.equal(s.view().go.act, "start");
  s.task.press("start", s.state, { fields: { pallet: s.marks.pallet, drop: s.marks.drop } });
  assert.deepEqual(await s.run(), ["start"]);
  assert.deepEqual(s.sent.start, { pallet: [4, -1, 0], drop: [7, 0, 90] });
  assert.equal(s.view().title, "내릴 곳으로 가고 있습니다");
});

test("a place is dragged for its way in, moved by its body and turned by its tail; a mere press points away from the truck", () => {
  const m = createMarks();
  assert.ok(mark(m, [4, 4], null, { truck: [0, 0, 0] }));
  assert.deepEqual(m.pallet, [4, 4, 45]);
  mark(m, [8, 0], [9, 0]);
  assert.equal(mark(m, [1, 3], [2, 3]), false); // both are there: the map moves
  mark(m, [8, 0], [7, 1]);
  assert.deepEqual(m.drop, [7, 1, 0]);
  mark(m, [7 - tailM(70), 1], [7, 0]); // its tail, now below it
  assert.deepEqual(m.drop, [7, 1, 90]);
  assert.equal(mark(m, [4, 4], [5, 5], { only: ["drop"] }), false);
  m.clear("drop");
  m.down([2, 2], { scale: 70 });
  m.drop_new(); // a second finger: the map was meant
  assert.deepEqual([m.pallet, m.drop], [[4, 4, 45], null]);
});

test("after a STOP one press lifts it, gives the lease back and goes on", async () => {
  const s = mover({ hub: { ...DRIVE, round: ENDED("stop") }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "STOP 버튼 (console)" } }) });
  s.task.enter();
  assert.deepEqual(await s.run(), []);
  const v = s.view();
  assert.deepEqual([v.title, v.go.act, v.side[0][0]], ["STOP 을 눌러 멈췄습니다", "goon", "anew"]); // nothing runs: there is no round to end
  assert.match(v.text, /팔레트를 들고 있습니다/);
  s.task.press("next", s.state);
  assert.deepEqual(await s.run(), ["lease", "rearm", "release", "next"]);
});

test("[그만하기] is not called a STOP though the truck was stopped for it", () => {
  const s = mover({ hub: { ...DRIVE, round: ENDED("ended_by_person") }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "STOP 버튼 (console)" } }) });
  assert.deepEqual([s.view().title, s.view().go.act], ["그만두었습니다", "goon"]);
});

test("a round that still runs under the STOP goes on by itself once it is lifted", async () => {
  const s = mover({ hub: { ...DRIVE, round: RUNS }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "STOP 버튼 (console)" } }) });
  s.task.enter();
  assert.equal(s.view().side[0][0], "finish");
  s.task.press("next", s.state);
  assert.deepEqual(await s.run(), ["lease", "rearm", "release"]);
  assert.equal(s.task.job, null);
});

test("a STOP pressed again, or a long silence, ends what was asked for", async () => {
  const stopped = st({ mode: "STOPPED", control_gen: 5, why: { text: "STOP 버튼 (console)" } });
  const s = mover({ hub: { ...DRIVE, round: ENDED("stop") }, state: stopped });
  s.task.enter();
  s.task.press("next", s.state);
  s.state = { ...stopped, control_gen: 6 };
  assert.deepEqual(await s.run(), []);
  s.task.press("next", s.state);
  s.task.observe(s.state, s.hub);
  s.pass(30000);
  assert.deepEqual(await s.run(), []);
});

test("a fault is cleared once with its own count, and an emergency button held keeps saying so", async () => {
  const s = mover({ hub: { ...DRIVE, round: ENDED("fault") }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "보드 고장", faults: ["OVERCURRENT_L"], clear: true } }) });
  s.task.enter();
  s.task.press("next", s.state);
  assert.deepEqual(await s.run(), ["lease", "clear", "rearm", "release", "next"]);
  const e = mover({ hub: { ...DRIVE, round: ENDED("fault") }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "비상정지", faults: ["ESTOP_INPUT"] } }) });
  e.task.enter();
  e.task.press("next", e.state);
  await e.run(4, (what) => (what === "rearm" ? { t: "reject", reason: "estop" } : null));
  assert.equal(e.view().title, "비상정지 단추가 눌려 있습니다");
});

test("each end of a round says what happened and what to do, with one press", () => {
  for (const code of ["stop", "carrying", "forks_not_down", "drop_unreachable", "no_path", "place_unknown", "lease", "pallet_unread", "no_room", "camera", "wheels_stand", "wheel_encoder",
    "fault", "steering", "lift", "console", "ended_by_person", "other", "something_new", null]) {
    const v = mover({ hub: { ...DRIVE, round: ENDED(code) } }).view();
    assert.equal(v.go.act, "goon", code);
    assert.doesNotMatch(v.title + v.text + v.mid.replace(/<[^>]*>/g, ""), /[a-z_]{4,}|null|undefined/, code);
  }
  assert.deepEqual(mover({ hub: { ...DRIVE, round: ENDED("drop_unreachable") } }).view().marks, ["drop"]);
});

test("with the pallet down already, what is left is to back out", () => {
  const at = (over) => mover({ hub: { ...DRIVE, round: ENDED("no_room", { stage: "down", done: STAGES.slice(0, 5), carrying: true, ...over }) } }).view().text;
  assert.match(at({ lowered: true }), /팔레트는 이미 내렸습니다\. 이어 가면 포크를 마저 뺍니다\.$/);
  assert.match(at({ lowered: false }), /팔레트를 들고 있습니다\. 이어 가면 마저 내려놓습니다\.$/);
  assert.match(at({}), /이어 가면 마저 내려놓습니다\.$/); // a hub of before
});

test("a thing in the forks' way: what it is and for how long, and no button to go on by", () => {
  const s = mover({ hub: { ...DRIVE, round: { ...RUNS, stage: "in", step: 3, wait_code: "way_blocked", wait: "포크가 지나갈 자리에 물건이 보입니다 — 치우거나 비키면 스스로 이어 갑니다", wait_s: 12 } } }).view();
  assert.equal(s.title, "포크 앞이 비기를 기다립니다");
  assert.equal(s.text, "포크가 지나갈 자리에 물건이 보입니다. 치우거나 비키면 스스로 이어 갑니다. 12초째 기다리고 있습니다.");
  assert.deepEqual([s.tone, s.go, s.side], ["self", undefined, [["finish", "그만하기"]]]);
});

test("where the truck stands is asked when the map fits it in several places, and the round goes on", async () => {
  const at = [[0, 0, 0], [5, 0, 3.14]];
  const s = mover({ hub: { ...DRIVE, round: { ...RUNS, wait_code: "place_unknown", wait: "x" } }, state: st({ goto: { localize: { candidates: at } } }) });
  s.task.enter();
  assert.deepEqual([s.view().title, s.view().pick], ["차가 어디에 있나요?", "next"]);
  s.task.press("next", s.state, { pose: at[1] });
  assert.deepEqual(await s.run(), ["lease", "place", "release"]);
  assert.deepEqual(s.sent.place, { pose: at[1] });
});

test("telling where the truck is starts nothing by itself while new places are marked", async () => {
  const at = [[0, 0, 0], [5, 0, 3.14]];
  const s = mover({ hub: { ...DRIVE, round: ENDED("stop") }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "STOP 버튼 (console)" }, goto: { localize: { candidates: at } } }) });
  s.task.enter();
  s.anew = true;
  assert.equal(s.view().pick, "place");
  s.task.press("place", s.state, { pose: at[0] });
  assert.deepEqual(await s.run(), ["lease", "place", "release"]); // the STOP stands, the old round is not gone on with
  assert.equal(s.task.job, null);
  s.task.press("place", s.state, { pose: at[0] });
  await s.run(15, (what) => (what === "place" ? { t: "reject", reason: "stale_place" } : null));
  assert.equal(s.task.job, null); // not asked again and again with the lease in hand
  assert.match(s.view().mid, /다시 누르세요/);
});

test("a map that did not open is opened again by a press; a round with no way back known ends where it is", async () => {
  const s = mover({ hub: { ...DRIVE, child: null, failed: { step: "start" }, round: round() } });
  s.task.enter();
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().go.act, "reopen");
  s.task.reopen();
  assert.deepEqual(await s.run(), ["mode"]);
  const late = mover({ hub: { ...DRIVE, child: { mode: "teleop", listening: false }, failed: { step: "start" }, round: round() } }); // there, and not answering
  late.task.enter();
  assert.equal(late.view().go.act, "reopen");
  late.task.reopen();
  assert.deepEqual(await late.run(), ["mode"]);
  assert.equal(mover({ hub: { ...DRIVE, round: ENDED("other", { stage: "down", done: STAGES.slice(0, 6), home: null }) } }).view().go.act, "anew");
});

test("a silence ends what waited though no state has come yet", async () => {
  const s = mover();
  s.task.enter();
  s.task.observe(s.state, s.hub);
  s.task.press("start", s.state);
  s.pass(20000);
  assert.equal(s.task.step(s.state, { hub: s.hub, hasLease: false, doing: null }, () => assert.fail("asked")), null);
});

test("without a map the map comes first; another who drives is said, not raced", async () => {
  const s = mover({ hub: { ...HUB, teleop_variant: null, survey: { drive_map: { ready: false } }, round: round() } });
  s.task.enter();
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().title, "지도가 먼저 있어야 합니다");
  const o = mover({ state: st({ mode: "STOPPED", control_gen: 1, lease: { holder: "other" }, why: { text: "STOP 버튼" } }), hub: { ...DRIVE, round: ENDED("stop") } });
  o.task.enter();
  o.task.press("next", o.state);
  assert.deepEqual(await o.run(3), []);
  assert.match(o.view().text, /다른 화면이 차를 몰고/);
});

// ------------------------------------------------------------------ making a map
const SV = (over = {}) => ({ state: "ready", folder: "map_x_s1", record: null, explorer: null, ...over });
const MAPS = { problem: null, drive_map: { ready: false }, maps: [], build: null };
const PIC = { url: "/hub/map/a.png", origin_m: [0, 0], resolution_m: 0.05, width: 10, height: 10 };
const MADE = { folder: "map_x_s1", build: 1, report_sha256: "f", map_id: "a", drivable: true, refusals: [], warnings: [] };

function mapper({ hub = { ...HUB, teleop_variant: null, survey: MAPS, round: round() }, state = st({ survey: null }), explorer = true, name = "map_x" } = {}) {
  let t = 10000;
  const s = { hub, state, lease: false, asked: [], sent: {}, task: createSurveyTask({ now: () => t }), hands: createHands({ clientId: ME, now: () => t }), map: {} };
  const x = (over) => ({ ...s.state, survey: { ...s.state.survey, ...over } });
  const free = () => { s.lease = false; s.state = { ...s.state, lease: { holder: null } }; };
  const take = {
    mode: () => {
      s.hub = { ...s.hub, mode: "teleop", child: { mode: "teleop", listening: true }, teleop_variant: { kind: "survey", name } };
      s.state = st({ survey: SV({ folder: `${name}_s1`, explorer: explorer ? { state: "starting", holds_start: true } : null }) });
      free();
    },
    lease: () => { s.lease = true; s.state = { ...s.state, lease: { holder: ME } }; },
    rearm: () => { s.state = { ...s.state, mode: "PAUSED", why: null }; }, clear: () => {},
    begin: () => { s.state = x({ state: "started", explorer: explorer ? { state: "waiting", holds_start: false } : null }); },
    handoff: () => { free(); s.state = x({ explorer: { state: "driving", waits: null } }); s.state.lease = { holder: "explorer" }; },
    halt: () => { s.state = { ...x({ explorer: { state: "driving", waits: "person" } }), mode: "STOPPED", control_gen: (s.state.control_gen ?? 0) + 1, lease: { holder: null } }; },
    end: () => { s.state = x({ state: "ended", record: { complete: true } }); },
    build: () => { s.hub = { ...s.hub, survey: { ...s.hub.survey, build: { state: "running", folder: `${name}_s1`, step: 1, steps: 4 } } }; },
  };
  s.x = x;
  s.press = (kind) => s.task.press(kind, s.state, { fields: { name, title: "작업실" }, program: (q) => Boolean(q.survey?.folder?.startsWith(`${name}_`)) });
  s.run = async (n = 15, answer = null) => {
    for (let i = 0; i < n; i += 1) {
      t += 700;
      s.task.observe(s.state, s.hub);
      s.task.step(s.state, { hub: s.hub, hasLease: s.lease, doing: null }, (what, f, job) => {
        s.asked.push(what);
        s.sent[what] = f;
        if (what === "halt") job.stopped = true;
        const r = answer?.(what);
        if (r) return Promise.resolve(r);
        take[what]();
        return Promise.resolve({ t: "ack", ok: true });
      });
      await new Promise((r) => setImmediate(r));
    }
    return s.asked.splice(0);
  };
  s.pass = (ms) => { t += ms; };
  s.view = (over = {}) => pageView({ screen: "map", hands: s.hands, st: s.state, hub: s.hub, link: { down: false, ever: true }, now: t, hasLease: s.lease, clientId: ME,
    map: { task: s.task, dismissed: null, name: "12월 24일 오후 3시 10분", handedAt: null, startAt: null, handsOn: false, ...s.map, ...over } });
  s.task.enter();
  return s;
}

test("one press and the truck looks round the room by itself", async () => {
  const s = mapper();
  assert.match(s.view().mid, /data-act="auto"[\s\S]*data-act="byhand"[\s\S]*value="12월 24일 오후 3시 10분"/);
  s.press("auto");
  assert.deepEqual(await s.run(), ["mode", "lease"]); // the explorer is not there yet: nothing begins
  assert.deepEqual(s.sent.mode, { name: "map_x", title: "작업실" });
  assert.equal(s.view().title, "차를 준비하고 있습니다");
  s.state = s.x({ explorer: { state: "attached", holds_start: false } });
  assert.deepEqual(await s.run(), ["begin", "handoff"]);
  assert.equal(s.task.job, null);
  assert.equal(s.view().title, "방을 둘러보고 있습니다");
  assert.equal(s.view().tone, "self");
  assert.deepEqual(s.view().side, [["draw", "여기까지로 지도 만들기"]]);
});

test("a STOP while it looks round: one press goes on, and nothing goes on without it", async () => {
  const s = mapper({ state: { ...st({ mode: "STOPPED", control_gen: 4, why: { kind: "stop", clear: false } }), survey: SV({ state: "started", explorer: { state: "driving", waits: "person" } }) }, hub: { ...HUB, teleop_variant: { kind: "survey", name: "map_x" }, survey: MAPS } });
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().go.act, "surveyon");
  s.task.press("on", s.state);
  assert.deepEqual(await s.run(), ["lease", "rearm", "handoff"]);
  // pressed, and stopped again before the truck was handed over
  s.state = { ...s.state, mode: "STOPPED", control_gen: 7, lease: { holder: null }, survey: SV({ state: "started", explorer: { state: "driving", waits: "person" } }) };
  s.task.press("on", s.state);
  s.state = { ...s.state, control_gen: 8 };
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().go.act, "surveyon");
});

test("a map of what was seen so far: the explorer is stopped, the record ends after a stand, the hub draws", async () => {
  const s = mapper({ state: { ...st({ control_gen: 1 }), lease: { holder: "explorer" }, survey: SV({ state: "started", explorer: { state: "driving", waits: null } }) }, hub: { ...HUB, teleop_variant: { kind: "survey", name: "map_x" }, survey: MAPS } });
  s.task.press("draw", s.state, { fields: { folder: "map_x_s1" } });
  assert.deepEqual(await s.run(2), ["halt", "lease"]);
  s.state = { ...s.state, stopped_confirmed: false };
  assert.deepEqual(await s.run(6), []); // still rolling
  s.state = { ...s.state, stopped_confirmed: true };
  assert.deepEqual(await s.run(), ["end", "build"]);
  assert.deepEqual(s.sent.build, { folder: "map_x_s1" });
  assert.equal(s.view().title, "지도를 그리고 있습니다");
});

test("a build refused while the truck is let go is asked again, and not for ever", async () => {
  const s = mapper({ state: { ...st(), survey: SV({ state: "ended", record: { complete: true } }) }, hub: { ...HUB, teleop_variant: { kind: "survey", name: "map_x" }, survey: MAPS } });
  s.task.press("draw", s.state, { fields: { folder: "map_x_s1" } });
  let n = 0;
  assert.equal((await s.run(20, () => (++n < 3 ? { ok: false, why: "busy" } : null))).length, 3);
  s.hub = { ...s.hub, survey: MAPS };
  s.task.press("draw", s.state, { fields: { folder: "map_x_s1" } });
  assert.equal((await s.run(60, () => ({ ok: false, why: "busy" }))).length, 8);
  assert.equal(s.task.job, null);
});

test("by hand: begun at one press, and the person has the truck after it stood", async () => {
  const s = mapper({ explorer: false });
  s.press("hand");
  assert.deepEqual(await s.run(), ["mode", "lease", "begin"]);
  assert.equal(s.task.job, null);
  s.hands.enter(s.state);
  s.state = { ...s.state, mode: "TELEOP", armed: true };
  s.lease = true;
  assert.equal(s.view({ handsOn: true, startAt: 1e9 }).title.endsWith("초만 그대로 두세요"), true);
  const v = s.view({ handsOn: true, startAt: 0 });
  assert.equal(v.title, "벽을 따라 한 바퀴 도세요");
  assert.deepEqual([v.go.act, v.driving], ["draw", true]);
  // left half way: the map is there to be gone on with, and opening another is asked first
  assert.equal(s.view().go.act, "surveyhand");
  const mv = pageView({ screen: "move", hands: s.hands, st: { ...s.state, mode: "PAUSED", armed: false }, hub: { ...s.hub, survey: { ...MAPS, drive_map: { ready: true } }, round: round() }, link: { down: false, ever: true }, now: 0, hasLease: false, clientId: ME, move: { task: createRoundTask({ now: () => 0 }), marks: createMarks() } });
  assert.equal(mv.title, "만들던 지도가 남아 있습니다");
});

test("the map made: used at one press; one that did not come out says what to do", () => {
  const hub = (build, over = {}) => ({ ...HUB, mode: "off", child: null, teleop_variant: null, survey: { ...MAPS, build, ...over } });
  const s = mapper({ hub: hub({ state: "done", result: MADE }), state: null });
  assert.equal(s.view().go.act, "adopt");
  assert.equal(s.view({ dismissed: "map_x_s1" }).title, "지도를 만들까요?");
  s.hub = hub({ state: "failed", result: { ...MADE, drivable: false, refusals: [{ what: "l4", fix: "resurvey" }] } });
  assert.deepEqual([s.view().text, s.view().go.act], ["방을 다시 둘러봐야 합니다.", "dismiss"]);
  s.hub = hub({ state: "failed", result: { ...MADE, drivable: false, refusals: [{ what: "no_map", fix: "rebuild" }] } });
  assert.equal(s.view().go.act, "draw");
  s.hub = hub({ state: "done", result: MADE }, { drive_map: { ready: true, folder: "map_x_s1", build: 1 }, maps: [{ ...MADE, title: "<작업실>", picture: PIC }, { ...MADE, folder: "b_s1", made_at: 1798092600 }] });
  assert.match(s.view().mid, /&lt;작업실&gt;<\/b><small>지금 쓰는 지도[\s\S]*data-k="1"[\s\S]*<b>b<\/b>/);
});

test("the explorer gave up: said in plain words, and a person can go on", () => {
  const s = mapper({ state: { ...st(), survey: SV({ state: "started", explorer: { state: "ended", end: "match_lost", code: 3 } }) }, hub: { ...HUB, teleop_variant: { kind: "survey", name: "map_x" }, survey: MAPS } });
  assert.match(s.view().text, /제 자리를 찾지 못했습니다/);
  assert.deepEqual([s.view().go.act, s.view().side[0][0]], ["surveyhand", "draw"]);
  s.state = s.x({ explorer: { state: "ended", end: "some_new_code", code: 9 } });
  assert.doesNotMatch(s.view().text, /some_new_code/);
  s.state = { ...st(), survey: SV({ explorer: { state: "ended", end: "not_started" } }) };
  assert.match(s.view().mid, /스스로 돌 준비를 하지 못했습니다/);
});

test("not home, nobody at the controls: the map is made all the same, and only a person's stop waits for a person", () => {
  const s = mapper({ state: st(), hub: { ...HUB, teleop_variant: { kind: "survey", name: "map_x", finish: true }, survey: MAPS } });
  const at = (end, more = {}, x = {}) => { s.state = { ...st(), survey: SV({ state: "started", explorer: { state: "ended", end, handed_back: true, ...x } }), mode: "PAUSED", lease: { holder: null }, ...more }; return s.view(); };
  for (const end of ["return_failed", "aborted", "drive:match_lost", "some_new_code"]) {
    const v = at(end);
    assert.equal(v.title, "둘러보기가 끝났습니다", end);
    assert.match(v.text, /지금 자리에 서 있습니다.*스스로 지도를 그립니다/);
    assert.doesNotMatch(v.text, /some_new_code|undefined/);
    assert.deepEqual(v.side.map(([act]) => act), ["surveyhand", "draw"]);
  }
  for (const v of [at("left_teleop"), at("drive:closed"), at("return_failed", { mode: "STOPPED" }), at("return_failed", {}, { handed_back: null })]) assert.equal(v.title, "스스로 둘러보기를 멈췄습니다");
  s.hub = { ...s.hub, teleop_variant: { kind: "survey", name: "map_x" } }; // begun on the old page: nothing draws it but a press
  assert.equal(at("return_failed").title, "스스로 둘러보기를 멈췄습니다");
  assert.match(at("complete").text, /누르면 지도를 그립니다/);
});

test("another map is opened at one press", async () => {
  const s = mover();
  s.task.enter({ map: { folder: "b_s1", build: 1, report_sha256: "f" } });
  assert.equal(s.view().title, "지도를 여는 중입니다");
  const sent = [];
  for (let i = 0; i < 4; i += 1) {
    s.pass(2000);
    s.task.step(s.state, { hub: s.hub, hasLease: false, doing: null }, (what, f) => { sent.push([what, f.folder]); return Promise.resolve({ ok: true }); });
    await new Promise((r) => setImmediate(r));
  }
  assert.deepEqual(sent, [["use", "b_s1"]]);
  assert.equal(s.view().title, "팔레트가 있는 자리를 누르세요");
});

test("a STOP on the new program before its first word stands, a board's fault beside it too; one press goes on", async () => {
  for (const clear of [false, true]) {
    const s = mapper();
    s.press("auto");
    assert.deepEqual(await s.run(1), ["mode"]);
    s.state = { ...s.state, mode: "STOPPED", control_gen: 1, why: { clear } };
    assert.deepEqual(await s.run(4), []);
    assert.equal(s.view().go.act, "surveygo");
    s.task.press("auto", s.state);
    s.state = s.x({ explorer: { state: "attached", holds_start: false } });
    assert.deepEqual((await s.run(2)).slice(0, 2), ["lease", clear ? "clear" : "rearm"]); // the program is not begun again
  }
});

test("a map of what was seen while another page drives: its lease is waited for, and the wait can be left", async () => {
  const s = mapper({ state: { ...st({ control_gen: 1 }), lease: { holder: "other" }, survey: SV({ state: "started" }) }, hub: { ...HUB, teleop_variant: { kind: "survey", name: "map_x" }, survey: MAPS } });
  s.task.press("draw", s.state, { fields: { folder: "map_x_s1" } });
  assert.deepEqual(await s.run(1), ["halt"]);
  s.state = { ...s.state, lease: { holder: "other" } }; // a STOP leaves a hand's lease
  assert.deepEqual(await s.run(), []);
  assert.deepEqual(s.view().side, [["unpress", "그리기 그만두기"]]);
  s.state = { ...s.state, mode: "TELEOP", armed: true }; // and it drives on
  assert.deepEqual(s.view().side, [["unpress", "그리기 그만두기"]]);
  s.state = { ...s.state, mode: "PAUSED", armed: false, lease: { holder: null } };
  assert.deepEqual((await s.run()).slice(0, 2), ["lease", "end"]);
});

test("the growing map in a bare corridor is not held back by the walls it sees first, and its walls are one cell thick", () => {
  const N = 720;
  let seed = 7;
  const rnd = () => { seed = (seed * 1103515245 + 12345) % 2147483648; return (seed + 1) / 2147483649; };
  const noise = () => 0.015 * Math.sqrt(-2 * Math.log(rnd())) * Math.cos(2 * Math.PI * rnd());
  const m = createScanMap({ keepS: 1e9 });
  let [x, y, yaw] = [0, 0, 0];
  let [ox, oy, oyaw] = [0, 0, 0];
  for (let i = 0; i < 280; i += 1) { // 17 m along it; the lidar sees 12 m
    const k = 0.25 * Math.sin(i / 12);
    x += 0.06 * Math.cos(yaw); y += 0.06 * Math.sin(yaw); yaw += 0.06 * k;
    ox += 0.063 * Math.cos(oyaw); oy += 0.063 * Math.sin(oyaw); oyaw += 0.06 * (k + 0.03);
    const scan = Float32Array.from({ length: N }, (_, j) => {
      const a = yaw + (j * 2 * Math.PI) / N;
      const [dx, dy] = [Math.cos(a), Math.sin(a)];
      const r = Math.min(dx > 0 ? (28 - x) / dx : (-2 - x) / dx, dy > 0 ? (1 - y) / dy : (-1 - y) / dy);
      return r > 12 ? NaN : r + noise();
    });
    assert.ok(m.add({ pose: { x_m: ox, y_m: oy, yaw_rad: oyaw }, angle_min_rad: 0, angle_increment_rad: (2 * Math.PI) / N }, scan, i * 0.2));
  }
  const p = m.place([ox, oy, oyaw]);
  assert.ok(Math.hypot(p[0] - x, p[1] - y) < 0.6, `off by ${Math.hypot(p[0] - x, p[1] - y)}`);
  let thick = 0;
  for (let gx = 1; gx < 15; gx += 0.05) for (const side of [1, -1]) {
    let n = 0;
    for (let d = -0.3; d < 0.3; d += 0.05) n += m.at(gx + 0.01, side + d + 0.01) === "wall" ? 1 : 0;
    thick += n > 3 ? 1 : 0;
  }
  assert.ok(thick < 60, `${thick} of 560 places have more than three cells of wall`);
});

test("a round the person ended gives way to new places when they come back, not with the pallet on the forks", () => {
  const ended = (over) => ENDED("ended_by_person", { carrying: false, stage: "in", done: STAGES.slice(0, 2), ...over });
  assert.equal(setAside(ended()), true);
  assert.equal(setAside(ended({ carrying: true })), false);
  assert.equal(setAside(ENDED("stop", { carrying: false })), false); // stopped, not ended: it is gone on with
  assert.equal(setAside(round()), false);
  const s = mover({ hub: { ...DRIVE, round: ended() } });
  assert.equal(s.view().go.act, "goon");
  s.anew = true;
  assert.match(s.view().title, /팔레트가 있는 자리/);
  assert.deepEqual(s.view().side, [["oldround", "하던 작업 보기"]]);
});

test("a round of another map is not offered; the pallet it left on the forks is said", () => {
  const s = mover({ hub: { ...DRIVE, round: round({ carrying: true }) } });
  const v = s.view();
  assert.match(v.title, /팔레트가 있는 자리/);
  assert.match(v.mid, /먼저 내려놓으세요/);
  assert.equal(v.side, null);
});

test("a step done over and over says what it does, which time and for how long", () => {
  const s = mover({ hub: { ...DRIVE, round: { ...RUNS, stage: "in", step: 3, carrying: false, doing: "line_up", doing_n: 3 } } });
  assert.equal(s.view().title, "포크를 팔레트에 맞추고 있습니다 (3번째)");
  assert.match(s.view().mid, /data-live="took"/);
  assert.doesNotMatch(s.view().mid, /다시 하고/);
  s.hub = { ...DRIVE, round: { ...RUNS, stage: "ready", step: 1, carrying: false, begun_again: 2 } };
  assert.match(s.view().mid, /다시 하고 있습니다 \(3번째\)/);
  s.hub = { ...DRIVE, round: { ...RUNS, stage: "goto", step: 2, carrying: false, going_back: true } };
  assert.match(s.view().mid, /못 읽어서 앞자리로 다시 가서 봅니다/);
  assert.equal(doingWords({ doing: "line_up", doing_n: 1 }), "포크를 팔레트에 맞추고 있습니다");
  assert.equal(doingWords({ doing: "countdown", doing_n: 3 }), "곧 움직입니다");
  assert.equal(doingWords({ doing: "a_new_one", doing_n: 2 }), null); // a word the page does not know: the step's own
  assert.equal(tookWords(8), "");
  assert.equal(tookWords(42), "이 단계를 42초째 하고 있습니다.");
  assert.equal(tookWords(130.4), "이 단계를 2분 10초째 하고 있습니다.");
});

test("every button of the page has one thing it does", async () => {
  const { readFileSync, readdirSync } = await import("node:fs");
  const dir = new URL("../js/", import.meta.url);
  const page = readFileSync(new URL("page.js", dir), "utf8");
  const body = page.slice(page.indexOf("const ACT = {"), page.indexOf("\n};", page.indexOf("const ACT = {")));
  const names = [...body.matchAll(/^  (?:async )?"?([a-z-]+)"?\(/gm)].map((m) => m[1]);
  assert.deepEqual(names.filter((n, i) => names.indexOf(n) !== i), []); // a second one of the same name takes the first one's place
  const asked = new Set();
  for (const f of ["page.js", "cards.js", "moves.js", "surveys.js", "spot.js"].filter((x) => readdirSync(dir).includes(x))) {
    const text = readFileSync(new URL(f, dir), "utf8");
    for (const m of text.matchAll(/data-act="([a-z-]+)"|act: "([a-z-]+)"|side: \[\["([a-z-]+)"/g)) asked.add(m[1] ?? m[2] ?? m[3]);
  }
  assert.ok(asked.size > 8 && names.length > 8);
  assert.deepEqual([...asked].filter((n) => !names.includes(n)), []);
});

test("a map goes by the name a person gave it: its title, else the survey's own; one the page named goes by its day", () => {
  const made_at = new Date(2026, 11, 24, 13, 33).getTime() / 1000;
  assert.equal(titleOf({ folder: "261224-1_s1", title: "작업실", made_at }), "작업실");
  assert.equal(titleOf({ folder: "261224-1_s1", made_at }), "261224-1");
  assert.equal(titleOf({ folder: "261224-1_s3", made_at }), "261224-1 (3)");
  assert.equal(titleOf({ folder: "map_1224_133300_s1", made_at }), "12월 24일 오후 1시 33분에 만든 지도");
});

test("a truck whose reckoning of what is in the way ended is started anew from the card that says so", () => {
  const on = (warning, goal_id = "g") => st({ goto: { goal: { goal_id: "g", handed: true }, status: { goal_id, phase: "driving", warning } } });
  const card = (state) => mover({ hub: { ...DRIVE, round: RUNS }, state }).view();
  assert.deepEqual(card(on("layer_dead")).go, { label: "다시 켜기", act: "relive" });
  assert.deepEqual(card(on("layer_dead")).side.map(([act]) => act), ["finish"]);
  for (const other of [on("near_slow"), on(null), on("layer_dead", "before"), st()]) assert.equal(card(other).go ?? null, null);
  // pressed: another program, once the round ended and nobody holds the truck; not over what somebody began meanwhile
  const hub = (over = {}) => ({ ...DRIVE, child: { mode: "teleop", listening: true, pid: 7 }, round: ENDED("ended_by_person"), ...over });
  const r = () => ({ pid: 7, ended: false }), went = { pid: 7, ended: true };
  assert.equal(relives(r(), st(), hub({ round: RUNS })), "wait");
  assert.equal(relives(r(), st(), hub()), "ask");
  assert.equal(relives(r(), st({ lease: { holder: "someone" } }), hub()), "wait");
  assert.equal(relives(r(), null, hub({ child: null, switching: { to: "teleop" } })), "wait");
  assert.equal(relives(went, st(), hub({ round: RUNS })), "over");
  assert.equal(relives(r(), st(), hub({ child: { mode: "teleop", listening: true, pid: 8 } })), "over");
  assert.equal(relives(r(), st(), hub({ mode: "bench" })), "over");
  assert.match(mover({ hub: hub(), state: st({ lease: { holder: "someone" } }) }).view({ relives: true }).text, /다른 화면이/);
  assert.match(mover({ hub: hub(), state: st({ mode: "STOPPED", why: { text: "정지", faults: [] } }) }).view({ relives: true }).title, /다시 켜고 있습니다/);
});

test("a truck not found on its map yet is said to be looked for, and one of several like places is chosen on any screen", () => {
  const goto = (localize) => ({ map_id: "m", localize });
  const at = [1, 2, 0];
  const seen = (screen, localize, over = {}, state = {}) => {
    const s = truck({ hub: { ...DRIVE }, state: st({ goto: goto(localize), rear_axle_speed_mps: null, ...state }) });
    return s.view({ screen, starting: null, finding: 5000, ...over });
  };
  const two = { status: "accepted", pose: at, candidates: [at, [5, 0, 1]] };
  assert.match(seen("home", null).mid, /지도 어디에 있는지 찾고 있습니다.*data-live="finding"/s);
  assert.doesNotMatch(seen("home", null, { finding: 300 }).mid, /찾고 있습니다/);
  assert.doesNotMatch(seen("home", { status: "accepted", pose: at }, { finding: null }).mid, /어디에 있/);
  assert.match(seen("home", two, { finding: null }).mid, /2곳/);
  assert.equal(seen("home", two, { finding: null }).pick, "here");
  assert.equal(seen("home", null).pick, undefined);
  assert.match(seen("home", two, { finding: null, move: { task: { job: { kind: "place" } } } }).mid, /맞춰 보고 있습니다/);
  assert.equal(seen("home", two, {}, { mode: "STOPPED", why: { text: "정지: STOP 버튼(화면)", faults: [] } }).pick, undefined); // what is said first is the stop
  assert.match(seen("home", two, { finding: null, move: { task: { job: { kind: "place" } } } }, { lease: { holder: "someone" } }).mid, /다른 화면이 차를 몰고 있어/);
  assert.match(seen("home", two, { finding: null, move: { task: { job: null, refused: { step: "place" } } } }).mid, /다시 누르세요/);
  const taking = placeNote({ screen: "home", st: st({ goto: { ...goto(two), place: { place_id: "g", pose: at, choose: true } } }), finding: 100 });
  assert.match(taking.title, /맞춰 보고 있습니다/);
  assert.equal(taking.pick, undefined);
  assert.equal(placeNote({ screen: "drive", st: st({ goto: { ...goto(two), place: { choose: true } } }), finding: 100, hasLease: true }).text, ""); // it may be driven meanwhile
  // driving: the words change under a held stick, the card does not; a place is told only with the control in hand
  const cards = [null, two, { status: "accepted", pose: at }].map((l) => seen("drive", l, { hasLease: true }).mid);
  assert.equal(new Set(cards).size, 1);
  assert.equal(seen("drive", two, { hasLease: true }).pick, "here");
  assert.equal(seen("drive", two, { hasLease: false }).pick, undefined);
  const state = (over) => st({ goto: goto(null), rear_axle_speed_mps: null, ...over });
  assert.match(placeNote({ screen: "drive", st: state({ armed: true }), finding: 5000 }).text, /조금 몰았다 세우면/);
  assert.match(placeNote({ screen: "drive", st: state({ armed: true, rear_axle_speed_mps: 0.4 }), finding: 5000 }).text, /차를 세우면/);
});

test("the first screen says that the truck's program is coming up, and a long first start why", () => {
  const s = truck({ hub: { ...HUB, child: { mode: "teleop", listening: false } }, state: null });
  const said = (ms, over = {}) => s.view({ screen: "home", starting: ms, finding: null, ...over });
  assert.match(said(3000).mid, /프로그램을 준비하고 있습니다.*10초쯤/s);
  assert.match(said(20000).mid, /1분쯤/);
  s.hub = HUB; // it answers, this page's connection just follows
  assert.match(said(null, { link: { down: true, ever: false, since: 9000 } }).mid ?? "", /준비하고 있습니다/);
});

test("what slows or holds a truck driving over the map is told under what it does", () => {
  const on = (warning, over = {}) => st({ goto: { goal: { goal_id: "g", handed: true }, status: { goal_id: "g", phase: "driving", warning }, ...over } });
  assert.match(onTheWay(on("near_slow")), /가까워 느리게/);
  assert.match(onTheWay(on("way_again")), /다시 찾습니다/);
  const waits = (warning, waited_s) => onTheWay(on(warning, { status: { goal_id: "g", phase: "driving", warning, waited_s } }));
  assert.equal(waits("wait_scans", 7.9), "라이다 값이 늦어 서서 기다립니다. 들어오면 이어 갑니다. (7초째)");
  for (const w of ["wait_place", "wait_state", "lidar_off", "layer_dead", "no_scans"]) assert.match(waits(w, 12), /[.] \(12초째\)$/);
  assert.equal(waits("near_slow", null), "장애물이 가까워 느리게 갑니다.");
  for (const none of [null, st(), on(null), on("steer_short"), on("near_slow", { goal: null }), on("near_slow", { status: { goal_id: "before", warning: "near_slow" } })]) assert.equal(onTheWay(none), "");
  // words that come and go by themselves: the card, and a button being pressed on it, stay
  for (const [hub, state] of [[{ ...DRIVE, round: RUNS }, on("near_slow")], [DRIVE, on("near_slow")]]) {
    const s = truck({ hub, state });
    assert.match(s.view({ screen: "home" }).mid, /data-live="way"/);
  }
  const m = mover({ hub: { ...DRIVE, round: RUNS }, state: on("near_slow") });
  assert.match(m.view().text, /data-live="way"/);
});

test("the first screen says whether the truck can be driven now, else why not (trial of 2026-12-26)", () => {
  assert.match(driveWords(st()), /지금 몰 수 있습니다/);
  assert.match(driveWords(null), /준비한 뒤 몰 수 있습니다/);
  assert.match(driveWords(st({ lease: { holder: "someone" } })), /지금은 몰 수 없습니다.*다른 화면/);
  assert.match(driveWords(st({ lease: { holder: ME } }), { mine: true }), /지금 몰 수 있습니다/);
  assert.match(driveWords(st({ why: { text: "x", faults: ["ESTOP_INPUT"] } })), /비상정지 단추가 눌려 있습니다/);
  assert.match(driveWords(st({ notes: ["MCU STATE 없음 — USB 가 멈췄으면 주 전원을 재투입하세요(자동 리셋 없음)"] })), /대답하지 않습니다/);
  const clock = st({ notes: ["다른 말", "MCU 시계 확인 중 3/10 s — 확인 뒤 무장할 수 있습니다"] });
  assert.equal(readyIn(clock), 7);
  assert.equal(readyIn(st()), null);
  assert.match(driveWords(clock), /준비를 하고 있습니다.*data-live="wake"/);
  assert.match(driveWords(st({ notes: ["MCU 시계 확인 중 — 확인 뒤 무장할 수 있습니다"] })), /곧 몰 수 있습니다/);
  assert.match(driveWords(st({ teleop_allowed: false })), /지금은 몰 수 없습니다/);
  assert.match(driveWords(st({ drive_allowed: false })), /지금은 몰 수 없습니다/); // the forks alone may move
  const s = truck({ hub: HUB, state: st() });
  const home = (over = {}, v = {}) => { Object.assign(s, { state: st(over) }); return s.view({ screen: "home", starting: null, finding: null, ...v }); };
  assert.match(home().text, /지금 몰 수 있습니다/);
  assert.equal(home({ mode: "STOPPED", why: { text: "정지: STOP 버튼(화면)", faults: [] } }).text, "");
  assert.match(home({ mode: "STOPPED", why: { text: "정지", faults: ["ESTOP_INPUT"] } }).mid, /단추를 풀고/);
});

test("while it gets ready the controls say that they come on by themselves, and the forks that they move while held", () => {
  const s = truck({ hub: HUB, state: st() });
  assert.match(s.view({ screen: "drive" }).mid, /준비되면 저절로 켜집니다/);
  s.state = st({ mode: "TELEOP", armed: true, lease: { holder: ME } });
  const card = s.view({ screen: "drive", hasLease: true });
  assert.equal(card.driving, true);
  assert.doesNotMatch(card.mid, /저절로/);
  assert.match(card.mid, /누르고 있는 동안 움직입니다/);
});

test("the map's measure is 1 m where that can be seen, and a place is told from the truck's outline", () => {
  assert.equal(ruleM(70, 880), 1);
  assert.equal(ruleM(12, 880), 5);
  assert.equal(ruleM(600, 880), 0.5);
  const body = { nose_from_rear_m: 1.3, rear_overhang_m: 0.2, half_width_m: 0.3 };
  const at = { x_m: 1, y_m: 2, yaw_rad: Math.PI / 2 };
  const near = (p, m) => assert.ok(Math.abs(awayM(at, body, p) - m) < 1e-9, `${p}: ${awayM(at, body, p)}`);
  near([1, 5.3], 2); // 2 m before the forks
  near([1, 0.8], 1); // behind
  near([2.3, 2.5], 1); // beside
  near([1, 2.5], 0); // under it
});

test("the page before this one: standing is not driving, and a row of [정비] opens it at its own part", () => {
  const armed = (over, mine = true) => driveLine(st({ mode: "TELEOP", armed: true, ...over }), mine);
  assert.match(armed({ rear_axle_speed_mps: 0 }, false), /다른 화면이 조종 중/);
  assert.match(armed({ rear_axle_speed_mps: 0 }), /^서 있음/);
  assert.match(armed({ rear_axle_speed_mps: null }), /^지금 몰 수 있습니다/); // no wheel seen yet: standing is not said
  assert.match(armed({ rear_axle_speed_mps: -0.2 }), /^주행 중 · 속도 -0.20/);
  assert.match(armed({ rear_axle_speed_mps: null, parts: { applied_duty: [0.3, 0.3] } }), /^주행 중/);
  assert.equal(driveLine(st()), "");
  const done = [];
  const e = { offsetParent: null, disabled: false, scrollIntoView: () => done.push("seen"), click: () => done.push("click"), classList: { add() {}, remove() {} } };
  let [t, tick, stopped] = [0, null, false];
  const go = (hash) => arrive(hash, { find: () => e, showView: (v) => done.push(v), showTab: (v) => done.push(v), now: () => t, every: (f) => { tick = f; return () => { stopped = true; }; } });
  assert.equal(go("#none"), null);
  assert.deepEqual(done, []);
  go("#flash");
  tick();
  assert.deepEqual(done, ["monitor"]); // not there yet
  e.offsetParent = {};
  tick();
  assert.deepEqual(done, ["monitor", "seen", "click"]);
  assert.ok(stopped);
  go("#parts");
  [e.offsetParent, t, stopped] = [null, 21000, false];
  tick();
  assert.ok(stopped); // it did not come: looked for no longer
  assert.ok(Object.values(PARTS).every((p) => p.view && p.at));
});

// ------------------------------------------------------------------ sending the truck to a place
const GO = (over = {}) => ({ map_id: "m", child: true, localize: { status: "accepted", pose: [0, 0, 0], in_zone: true, candidates: [] }, place: null, snap: null, status: null, ended: null, goal: null, wheels_ok: true, ready: true, handoff_ok: false, ...over });
const goalFor = (id, over = {}) => ({ goal_id: id, goal: [3, 1], yaw: null, handed: false, confirmed: false, setter: ME, watcher: ME, waiting: null, ...over });
const sender = (state) => {
  let t = 1000;
  const task = createSpotTask({ now: () => t });
  task.enter();
  const s = { state, hasLease: false, sent: [], task, answers: {},
    press: () => task.press("go", s.state, { fields: { goal: [3, 1], yaw: null }, goalId: "g1", there: null }),
    async step(dt = 300) {
      t += dt;
      task.observe(s.state, DRIVE);
      task.step(s.state, { hub: DRIVE, hasLease: s.hasLease, doing: null }, (what, f, job) => {
        s.sent.push(what);
        if (what === "handoff") Object.assign(job, { given: true, givenAt: t });
        return Promise.resolve(s.answers[what] ?? { t: "ack" });
      });
      await new Promise((r) => setImmediate(r));
    },
    view: (over = {}) => spotView({ st: s.state, hub: DRIVE, task, tells: { job: null, refused: null }, place: null, sent: "g1", moved: false, nudging: false, relives: false, doing: null, hasLease: s.hasLease, clientId: ME, starting: null, hand: () => ({ driving: true, mid: "stick" }), ...over }) };
  return s;
};

test("the drive client that ended is told with its reason, on both pages, while the console starts it again", () => {
  const g = { ...GO(), child: false, ready: false, child_gone: { why: "연결이 끊김(1006)", times: 2, again_s: 4 } };
  const v = sender(st({ goto: g })).view({ sent: null });
  assert.match(v.title, /다시 켜고/);
  assert.match(v.text, /연결이 끊김\(1006\) \(2번째\)/);
  assert.match(goneWords(g.child_gone), /2번째 · 까닭: 연결이 끊김/);
});

test("one press sends the truck to the place marked: the control taken, the goal set, the control handed over and not taken back", async () => {
  const s = sender(st({ goto: GO() }));
  assert.match(s.view({ sent: null }).title, /어디로/);
  const ready = s.view({ sent: null, place: { at: [3, 1], yaw: null } });
  assert.equal(ready.go.act, "send");
  await s.step();
  assert.deepEqual(s.sent, []); // nothing before the press
  s.press();
  await s.step();
  [s.hasLease, s.state] = [true, st({ lease: { holder: ME }, goto: GO() })];
  await s.step();
  s.state = st({ lease: { holder: ME }, goto: GO({ goal: goalFor("g1") }) });
  await s.step();
  assert.match(s.view().title, /갈 자리를 찾고/);
  s.state = st({ lease: { holder: ME }, goto: GO({ goal: goalFor("g1"), snap: { goal_id: "g1", pose: [3, 1, 0], confirm: false }, handoff_ok: true }) });
  await s.step();
  assert.deepEqual(s.sent, ["lease", "set", "handoff"]);
  [s.hasLease, s.state] = [false, st({ goto: s.state.goto })];
  assert.equal(s.view().side, undefined); // it may start any moment: only a STOP takes that back
  assert.match(s.view().text, /STOP/);
  for (let i = 0; i < 5; i += 1) await s.step(); // free for a moment: the drive client's to take
  assert.deepEqual(s.sent, ["lease", "set", "handoff"]);
  s.state = st({ mode: "TELEOP", armed: true, lease: { holder: "client" }, goto: GO({ goal: goalFor("g1", { handed: true }), status: { goal_id: "g1", phase: "driving", remaining_m: 2.31 } }) });
  await s.step();
  assert.equal(s.task.job, null);
  assert.equal(s.view().tone, "self");
  assert.equal(leftWords(s.state), "2.3 m 남았습니다.");
  assert.equal(watched(s.state, ME).goal_id, "g1");
  assert.equal(watched(s.state, "other"), null);
});

test("a free spot farther off is asked about once, no way there and a STOP leave the place to be sent again or changed", async () => {
  const s = sender(st({ lease: { holder: ME }, goto: GO({ goal: goalFor("g1"), snap: { goal_id: "g1", pose: [4, 1, 0], moved_m: 0.8, confirm: true } }) }));
  s.hasLease = true;
  s.press();
  await s.step();
  assert.deepEqual(s.sent, []);
  assert.match(s.view().title, /80 cm 옮긴/);
  assert.equal(s.view().go.act, "sendthere");
  s.task.job.there = [9, 9, 0]; // agreed to another spot than the one now found
  await s.step();
  assert.deepEqual(s.sent, []);
  assert.equal(s.view().go.act, "sendthere");
  s.task.job.there = [4, 1, 0];
  await s.step();
  assert.deepEqual(s.sent, ["confirm"]);
  s.state = st({ goto: GO({ goal: goalFor("g1"), snap: { goal_id: "g1", pose: null, reason: "no_path" } }) });
  await s.step();
  assert.equal(s.task.job, null);
  assert.match(s.view({ place: { at: [3, 1], yaw: null } }).title, /갈 수 없습니다/);
  assert.match(s.view({ place: { at: [2, 1], yaw: null }, moved: true }).title, /여기로 보낼까요/);
  s.press();
  s.state = st({ mode: "STOPPED", control_gen: 5, why: { text: "정지: STOP 버튼(화면)", faults: [] }, goto: GO({ ended: { goal_id: "g1", end: "stopped", reason: "console" } }) });
  await s.step();
  assert.equal(s.task.job, null); // a STOP ends the press
  const stop = s.view({ place: { at: [3, 1], yaw: null } });
  assert.deepEqual([stop.tone, stop.go.act], ["stop", "send"]);
});

test("what keeps the truck from being sent says what to do, in plain words", () => {
  const see = (g, over = {}, state = {}) => sender(st({ goto: GO(g), ...state })).view(over);
  assert.equal(see({ wheels_ok: false, ready: false }).go.act, "nudge");
  const none = (lacks) => sender(st({ goto: null })).view({ lacks }).title;
  assert.match(none(1500), /여는 중/); // the map was asked for just now: the program before is still heard
  assert.match(none(25000), /보낼 수 없습니다/);
  assert.match(see({ wheels_ok: false }, { nudging: true }).title, /조금 움직이세요/);
  assert.match(see({ localize: { status: "accepted", pose: [0, 0, 0], in_zone: false } }).title, /구역 밖/);
  assert.equal(see({ localize: { status: "accepted", pose: [0, 0, 0], candidates: [[0, 0, 0], [5, 0, 0]] } }).pick, "place");
  const waits = (waiting) => see({ goal: goalFor("g1", { handed: true, waiting }) });
  assert.equal(waits({ why: "goto_watch_lost", press: true }).go.act, "spoton");
  assert.equal(waits({ why: "goto_watch_lost", press: false }).go, undefined);
  assert.equal(see({ goal: goalFor("g1", { handed: true }), status: { goal_id: "g1", warning: "layer_dead" } }).go.act, "relive");
  assert.match(see({ ended: { goal_id: "g1", end: "arrived", error_m: 0.06, warning: "short" } }).text, /서기로 한 자리에서 6 cm.*더 다가갈 수 없어/);
  const goes = (watcher) => see({ goal: goalFor("g1", { handed: true, watcher }) }).mid;
  assert.match(goes(ME), /닫으면 차가 섭니다/);
  assert.doesNotMatch(goes("another"), /닫으면/);
  for (const reason of ["way_blocked", "a_code_nobody_knows", null]) {
    const card = see({ ended: { goal_id: "g1", end: "failed", reason } }, { place: { at: [1, 1], yaw: 0 } });
    assert.equal(card.go.label, "다시 보내기");
    assert.doesNotMatch(card.title + card.text, /[a-z]_|null|undefined/);
  }
});

test("a place on the map: a press puts it, a drag from it turns the truck there, a drag elsewhere moves the map", () => {
  const s = createSpot();
  assert.equal(s.down([1, 1], 50, [100, 100]), true);
  s.up();
  assert.deepEqual(s.place, { at: [1, 1], yaw: null });
  s.down([1.1, 1], 50, [100, 100]);
  s.move([1, 3], [95, 0]);
  s.up();
  assert.deepEqual([s.place.at, Math.round(s.place.yaw * 100)], [[1, 1], 157]);
  assert.equal(s.down([4, 1], 50, [200, 100]), false);
  s.move([4, 1], [250, 100]); // the map went with the finger: the same point of it below
  s.up();
  assert.deepEqual(s.place.at, [1, 1]);
  s.down([4, 1], 50, [200, 100]);
  s.move([4, 1], [205, 100]);
  s.up();
  assert.deepEqual(s.place, { at: [4, 1], yaw: null });
  s.down([4, 1], 50, [200, 100]);
  s.move([4, 9], [200, 0]);
  s.letgo(); // a second finger
  assert.deepEqual(s.place, { at: [4, 1], yaw: null });
  const { goal } = goalOf({ at: [4, 1], yaw: 0 });
  assert.deepEqual(goal.map((v) => Math.round(v * 100)), [344, 100]); // the rear axle, the truck's middle on the place
});

test("a press that waits gives way to what only a person can do: the place among several, wheels not seen, outside the zone", async () => {
  for (const g of [{ localize: { status: "searching", candidates: [[0, 0, 0], [5, 0, 0]] } }, { wheels_ok: false }, { localize: { status: "accepted", pose: [0, 0, 0], in_zone: false } }]) {
    const s = sender(st({ goto: GO({ localize: { status: "searching", candidates: [] }, ready: false }) }));
    s.press();
    await s.step();
    assert.ok(s.task.job);
    s.state = st({ goto: GO({ ready: false, ...g }) });
    await s.step();
    assert.equal(s.task.job, null);
    assert.ok(s.view({ sent: "g1" }).title);
  }
});

// ------------------------------------------------------------------ the same pallet again (one real pallet: there and back)
test("after a job its pallet and the place it came from are taken with one press each; a drag marks another place", () => {
  const over = { state: "done", done: ["ready", "goto", "in", "lift", "carry", "down", "home"], pallet: [1, 1, 0], drop: [4, 3, 90] };
  const offers = roundOffers(over);
  const m = createMarks();
  const at = (p) => m.down(p, { scale: 50, truck: [0, 0, 0], offers: offered(offers, m) });
  assert.deepEqual(offered(offers, m), { what: "pallet", places: [[4, 3, 90]] });
  at([4.1, 3.2]);
  m.up();
  assert.deepEqual(m.pallet, [4, 3, 90]); // the place and the way, as it was put down
  assert.deepEqual(offered(offers, m), { what: "drop", places: [[1, 1, 0]] });
  at([1.1, 0.9]);
  m.up();
  assert.deepEqual([m.drop, offered(offers, m)], [[1, 1, 0], null]);
  m.clear();
  at([4.1, 3.2]);
  m.move([5.1, 3.2], 50);
  m.up();
  assert.deepEqual(m.pallet, [4.1, 3.2, 0]); // dragged: a person's own
  m.clear();
  at([8, 8]);
  m.up();
  assert.deepEqual(m.pallet, [8, 8, 45]); // elsewhere: as before
  assert.deepEqual(over.drop, [4, 3, 90]);
  assert.deepEqual(roundOffers({ ...over, placed: [4.08, 2.96, 84] }).pallet, [[4.08, 2.96, 84]]); // where it came to stand
});

test("an offered place is taken by its box or its name at any zoom, not from beside it; under a handle by a press that stays", () => {
  const p = [4, 3, 0], places = [p];
  for (const s of [40, 100, 250]) {
    for (const at of [[4, 3], [4.29, 3.2], [4.15, 3 + nameUp(s) / s]]) assert.equal(offerAt(places, at, s), p, `${s} ${at}`);
    assert.equal(offerAt(places, [4.295 + 20 / s, 3], s), undefined);
    assert.equal(offerAt(places, [4, 3 - 0.2275 - 20 / s], s), undefined);
  }
  const m = createMarks();
  const offers = { what: "drop", places: [[3.1025, 3, 0]] }; // its middle on the handle that turns the pallet's mark
  m.set("pallet", p);
  assert.ok(m.down([3.25, 3], { scale: 80, offers }));
  m.move([3.27, 3.05], 80);
  m.up();
  assert.deepEqual([m.pallet, m.drop], [p, [3.1025, 3, 0]]);
  m.set("drop", null);
  m.down([3.25, 3], { scale: 80, offers });
  m.move([4, 2], 80);
  m.up();
  assert.deepEqual([m.pallet, m.drop], [[4, 3, 90], null]); // dragged: the handle
});

test("nothing is offered while a round runs or before its pallet is down, nor a drop where the pallet is", () => {
  const r = { state: "stopped", done: ["ready", "goto", "in", "lift"], pallet: [1, 1, 0], drop: [4, 3, 90] };
  assert.equal(offered(roundOffers(r), createMarks()), null);
  assert.equal(offered(roundOffers({ ...r, state: "running", done: [...r.done, "carry", "down"] }), createMarks()), null);
  assert.equal(offered(roundOffers(null), createMarks()), null);
  assert.equal(offered({ pallet: [], drop: [[1, 1, 0]] }, { pallet: [1.1, 1, 0], drop: null }), null);
});

test("the seconds until the truck can be driven only go down; the last two are told without a number", () => {
  const left = createCountdown();
  assert.deepEqual([12, 9, 11, 7, 10].map(left), [12, 9, 9, 7, 7]);
  assert.equal(inWords(left(19)), "7초 뒤에");
  assert.equal(inWords(left(2)), "곧");
  assert.equal(inWords(left(9)), "곧");
  assert.equal(left(null), null);
  assert.equal(left(10), 10); // another program
});
test("a drop too near a wall for the truck is told as it is marked, with the nearest place that goes, and keeps nobody", () => {
  const row = (x0, x1, y) => Array.from({ length: Math.round((x1 - x0) / 0.05) }, (_, i) => [x0 + (i + 0.5) * 0.05, y]);
  const wide = { step: 0.05, free: (x, y) => Math.abs(x) < 8 && Math.abs(y) < 5 };
  const say = ([dx, dy]) => `${dx.toFixed(2)},${dy.toFixed(2)}`;
  const at = [4, 0, 0], side = (gap) => row(0, 6, 0.2275 + gap + 0.025); // its surface so far from the pallet's side
  const told = wallNote(side(0.3), wide, at, say);
  assert.match(told.text, /벽까지 30 cm 라.*지도에서 0\.00,-0\.20 옮기면/);
  assert.deepEqual(told.to, [4, -0.2, 0]);
  assert.equal(wallNote(side(0.3), wide, told.to, say), null); // moved there, nothing is said
  assert.equal(wallNote(side(0.5), wide, at, say), null);
  const front = (gap) => row(-1, 1, 0).map(([y]) => [4 + 0.295 + gap + 0.025, y]);
  assert.equal(wallNote(front(0.35), wide, at, say), null); // ahead it may come nearer than beside
  assert.match(wallNote(front(0.3), wide, at, say).text, /벽까지 30 cm/); // refused on the way there in the mock (2026-12-29)
  assert.match(wallNote(front(0.15), wide, at, say).text, /벽까지 15 cm/);
  assert.equal(wallNote(row(4.05, 4.25, 0.2), wide, at, say), null); // the pallet itself, on the map
  const post = [[4.125, 0.275]]; // a thin one: the place is not moved on to it (Codex 2026-12-29)
  const round = { step: 0.05, free: (x, y) => wide.free(x, y) && !(Math.abs(x - 4.125) < 0.026 && Math.abs(y - 0.275) < 0.026) };
  assert.ok(wallNote(post, round, at, say).to[1] < -0.1);
  const seen = { step: 0.05, free: (x, y) => wide.free(x, y) && !(y < -0.3 && x > 3.9) }; // nor on to a floor never seen
  assert.ok(wallNote(side(0.3), seen, at, say).to?.[1] !== -0.2);
  const pen = [...side(0.3), ...row(0, 6, -0.55)];
  const none = wallNote(pen, { step: 0.05, free: (x, y) => Math.abs(y) < 0.5 }, at, say);
  assert.equal(none.to, null);
  assert.match(none.text, /벽에서 먼 곳을 찍으세요/);
  assert.deepEqual([wallNote([], wide, at, say), wallNote(side(0.1), null, at, say), wallNote(side(0.1), wide, null, say)], [null, null, null]);
});

test("a platform's round goes the way a pallet's does: a STOP lifted, the lease given back, then asked for once", async () => {
  const s = mover({ hub: { ...DRIVE, round: round() }, state: st({ mode: "STOPPED", control_gen: 5, why: { text: "STOP 버튼 (console)" } }) });
  s.task.enter();
  s.task.press("scan", s.state, { fields: { id: "p1", at: [1, 2] } });
  const refuse = (what) => { if (what !== "scan") return null; s.hub = { ...s.hub, round: { ...round(), scan: { running: true } } }; return { ok: true }; };
  assert.deepEqual(await s.run(15, refuse), ["lease", "rearm", "release", "scan"]);
  assert.deepEqual(s.sent.scan, { id: "p1", at: [1, 2] });
  assert.equal(s.task.job, null);
  assert.equal(selfDriving(s.state, s.hub), "scan");
  assert.match(pageView({ screen: "home", hands: createHands({ clientId: ME, now: () => 0 }), st: st(), hub: s.hub, link: { down: false, ever: true }, now: 0, hasLease: false, clientId: ME }).mid, /플랫폼 둘레를/);
});

const LOOK = (over) => ({ localize: { status: "none", pose: null, in_zone: false, candidates: [], look: { status: "refused", reason: "few_inliers", place_id: null, best: null, asks: null, ...over } }, place: null });
test("where no place fits for some looks the nearest is shown, and the person says it is there or puts the truck down themselves", async () => {
  const best = { pose: [1, 2, 0.5], share: 0.49 };
  const state = (over, more) => st({ goto: { ...LOOK(over), ...more } });
  assert.equal(unplaced(state({})), null); // the first looks: it is only looked for
  for (const see of [(s) => mover({ state: s }).view(), (s) => sender({ ...s, goto: GO({ ...s.goto, ready: false }) }).view(), (s) => placeNote({ screen: "home", st: s, finding: 5000 })]) {
    const v = see(state({ best }));
    assert.equal(v.title, "차가 여기 있나요?");
    assert.deepEqual([v.go.act, v.side[0][0], v.lost.at, v.lost.asks], ["itishere", "putdown", [1, 2, 0.5], false]);
    const asks = see(state({ asks: { pose: [3, 1, 0], share: 0.2 }, place_id: "p1", best }, { place: { place_id: "p1", choose: false } }));
    assert.equal(asks.title, "벽과 잘 안 맞습니다. 그래도 여기인가요?");
    assert.deepEqual(asks.lost.at, [3, 1, 0]); // what they showed, not the best of before
    const waits = see(state({ best }, { place: { place_id: "p2", choose: false } })); // told, and not looked at yet
    assert.ok(!waits.lost);
  }
  const hand = mover({ state: state({ best }) }).view({ byHand: true });
  assert.deepEqual([hand.go, hand.side[0][0], hand.lost.hand], [undefined, "noputdown", true]);
  assert.match(hand.text, /포크 쪽으로 끄세요/);
  const s = mover({ state: state({ best }) });
  s.task.enter();
  s.task.press("place", s.state, { pose: [1, 2, 0.5], sure: true });
  await s.run();
  assert.deepEqual(s.sent.place, { pose: [1, 2, 0.5], sure: true });
});

test("a round that waits for the truck's place asks for it the same way, and goes on once told", () => {
  const goto_ = LOOK({ best: { pose: [1, 2, 0.5], share: 0.49 } });
  const v = mover({ hub: { ...DRIVE, round: { ...RUNS, wait_code: "place_unknown", wait: "x" } }, state: st({ goto: goto_ }) }).view();
  assert.deepEqual([v.lost.what, v.side.map(([a]) => a)], ["next", ["putdown", "finish"]]);
  const stopped = mover({ hub: { ...DRIVE, round: ENDED("stop") }, state: st({ goto: goto_ }) }).view();
  assert.deepEqual([stopped.lost?.what, stopped.side.map(([a]) => a)], ["place", ["putdown", "anew"]]);
  assert.equal(placeNote({ screen: "drive", st: st({ goto: goto_ }), finding: 5000 }).lost, undefined); // the sticks are there
  assert.ok(overScan(v)); // and before the card of a platform being measured, which waits for it too
  const told = mover({ hub: { ...DRIVE, round: ENDED("place_unknown", { why: "failed lost" }) }, state: st({ goto: GO() }) }).view({ placed: true });
  assert.deepEqual([told.title, told.go.act], ["차 자리를 찾았습니다", "goon"]); // one that had ended: a press goes on with it
});
