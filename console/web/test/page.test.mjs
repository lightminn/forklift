import { test } from "node:test";
import assert from "node:assert/strict";
import { createHands, drivable, selfDriving } from "../js/hands.js";
import { pageView } from "../js/pageview.js";
import { classify } from "../js/pagemap.js";
import { createScanMap } from "../js/scanmap.js";
import { batteryWords, stopWords, waitWords } from "../js/words.js";

const ME = "me";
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
  s.h.enter();
  assert.deepEqual(await s.run(), ["lease", "teleop", "arm"]);
  assert.ok(drivable(s.state, s.lease));
  assert.equal(s.view().title, "직접 몰고 있습니다");
});

test("the hub's program is switched on first", async () => {
  const s = truck({ hub: { ...HUB, mode: "bench", child: { mode: "bench", listening: true } } });
  s.h.enter();
  assert.deepEqual(await s.run(), ["mode", "lease", "teleop", "arm"]);
});

test("a STOP stands until the press, and one press is enough", async () => {
  const s = truck();
  s.h.enter();
  await s.run();
  s.h.halt("stop");
  s.state = st({ mode: "STOPPED", lease: { holder: ME }, why: { tone: "stop", text: "정지: STOP 버튼(화면) — 다시 무장", faults: [] } });
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().title, "STOP 을 눌러 멈췄습니다");
  assert.equal(s.view().go.label, "이어 가기");
  s.h.press();
  assert.deepEqual(await s.run(), ["rearm", "teleop", "arm"]);
});

test("a stop of the truck's own while driving is not lifted by the page", async () => {
  const s = truck();
  s.h.enter();
  await s.run();
  s.state = st({ mode: "STOPPED", lease: { holder: ME }, why: { tone: "stop", text: "x", faults: ["OVERCURRENT_L"] } });
  assert.deepEqual(await s.run(), []);
  assert.match(s.view().title, /왼쪽 바퀴/);
  assert.equal(s.view().go.label, "이어 가기");
});

test("a STOP pressed elsewhere while another drives is not lifted when the truck is free again", async () => {
  const s = truck({ state: st({ mode: "TELEOP", armed: true, lease: { holder: "other" } }) });
  s.h.enter();
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().title, "다른 화면에서 차를 몰고 있습니다");
  s.state = st({ mode: "STOPPED", why: { tone: "stop", text: "정지: STOP 버튼(화면)", faults: [] } });
  assert.deepEqual(await s.run(), []);
  assert.equal(s.view().go.label, "이어 가기");
});

test("the truck free again is taken without another press", async () => {
  const s = truck({ state: st({ mode: "TELEOP", armed: true, lease: { holder: "other" } }) });
  s.h.enter();
  await s.run();
  s.state = st();
  assert.deepEqual(await s.run(), ["lease", "teleop", "arm"]);
});

test("a cut: by itself when the truck says so, by one press when it was long", async () => {
  for (const [how, asked] of [["auto", ["lease", "teleop", "arm"]], ["press", []]]) {
    const s = truck();
    s.h.enter();
    await s.run();
    s.lease = false;
    s.state = st({ hand_back: { id: 1, client_id: ME, how } });
    assert.deepEqual(await s.run(), asked, how);
    if (how === "press") assert.equal(s.view().title, "연결이 돌아왔습니다");
  }
});

test("a window left: nothing is asked for until the press", async () => {
  const s = truck();
  s.h.enter();
  await s.run();
  s.h.halt("away");
  s.state = st({ ...s.state, armed: false });
  assert.deepEqual(await s.run(), []);
  assert.match(s.view().title, /다른 창/);
});

test("a stale answer is asked again and never shown", async () => {
  const s = truck();
  s.h.enter();
  let n = 0;
  const asked = await s.run(20, (what) => (what === "arm" && (n += 1) < 3 ? { t: "reject", reason: "stale_control" } : null));
  assert.deepEqual(asked, ["lease", "teleop", "arm", "arm", "arm"]);
  assert.equal(s.h.refused, null);
});

test("a code nobody wrote words for is never on the card", async () => {
  const s = truck();
  s.h.enter();
  await s.run(20, () => ({ t: "reject", reason: "weird_new_code", detail: "None" }));
  const v = s.view();
  assert.doesNotMatch(JSON.stringify(v), /weird|None|undefined|null초/);
  assert.equal(stopWords({ text: "정지: weird_code", faults: ["NEW_BIT"] }).title, "차가 스스로 멈췄습니다");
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
  s.h.enter();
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
  assert.deepEqual([235, 170, 70, 0].map(classify), ["wall", "erased", "floor", "unseen"]);
});
