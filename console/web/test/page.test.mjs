import { test } from "node:test";
import assert from "node:assert/strict";
import { createHands, drivable, selfDriving } from "../js/hands.js";
import { pageView } from "../js/cards.js";
import { classify } from "../js/pagemap.js";
import { createScanMap, driftOf, scanEnds } from "../js/scanmap.js";
import { batteryWords, forkWords, stopWords, waitWords } from "../js/words.js";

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
