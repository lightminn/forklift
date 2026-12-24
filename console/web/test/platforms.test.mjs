import test from "node:test";
import assert from "node:assert/strict";
import { hubRequest } from "../js/hub.js";
import { asDrawn, createPlatforms, edgeAt, inside, into, outOf, platformView, settle, toKeep, turnAt, under, wallAngle, putOnto } from "../js/platforms.js";
import { BOX } from "../js/moves.js";
import { clearOf } from "../js/pagemap.js";

const line = (deg, off, n = 60) => Array.from({ length: n }, (_, i) => { // a wall through off beside (0, 0)
  const [c, s] = [Math.cos((deg * Math.PI) / 180), Math.sin((deg * Math.PI) / 180)];
  const t = (i - n / 2) * 0.05;
  return [t * c - off * s, t * s + off * c];
});
const make = (cells = []) => { let n = 0; return createPlatforms({ walls: () => cells, newId: () => `p${(n += 1)}` }); };
const near = (a, b, eps = 0.02) => assert.ok(Math.abs(a - b) <= eps, `${a} is not ${b}`);

test("the direction is that of the wall beside, and none where there is no wall", () => {
  for (const deg of [0, 20, 45, 73]) near(wallAngle(line(deg, 0.3), [0, 0]), deg, 2);
  assert.equal(wallAngle([], [0, 0]), null);
});
test("a drag from corner to corner makes one, along the wall", () => {
  const ps = make(line(20, 0.3));
  ps.down([0, 0], 60);
  const [c, s] = [Math.cos(Math.PI / 9), Math.sin(Math.PI / 9)];
  ps.move([1.2 * c + 0.6 * s, 1.2 * s - 0.6 * c]);
  const p = ps.up();
  near(p.deg, 20, 2);
  near(p.deep, 1.2, 0.05);
  near(p.wide, 0.6, 0.05);
  assert.equal(ps.picked.id, "p1");
});
test("a slip of the finger makes none", () => {
  const ps = make();
  ps.down([0, 0], 60);
  ps.move([0.05, 0.03]);
  assert.equal(ps.up(), null);
  assert.equal(ps.list.length, 0);
});
test("it is moved, an edge pulled with the other side staying, turned, sized and removed", () => {
  const ps = make();
  ps.down([0, 0], 60);
  ps.move([1, 0.6]);
  ps.up();
  ps.down([0.5, 0.3], 60);
  ps.move([1.5, 0.3]);
  near(ps.up().x, 1.5);
  const front = edgeAt(ps.picked, "front");
  ps.down(edgeAt(ps.picked, "back"), 60);
  ps.move([2.5, 0.3]);
  near(ps.up().deep, 1.5);
  edgeAt(ps.picked, "front").forEach((v, i) => near(v, front[i]));
  const p = ps.picked;
  const [tx, ty] = turnAt(p, 60);
  ps.down([tx, ty], 60);
  const a = Math.PI / 6;
  ps.move([p.x + (tx - p.x) * Math.cos(a) - (ty - p.y) * Math.sin(a), p.y + (tx - p.x) * Math.sin(a) + (ty - p.y) * Math.cos(a)]);
  near(ps.up().deg, 30, 0.2);
  ps.size("high", 0.12);
  ps.size("wide", -1);
  assert.equal(ps.picked.high, 0.12);
  near(ps.picked.wide, 0.6);
  assert.ok(inside(ps.picked, [p.x, p.y]));
  ps.remove();
  assert.equal(ps.list.length, 0);
});
test("an edge pulled near a wall stands against it", () => {
  const ps = make(line(0, 1));
  ps.down([-0.5, 0.2], 60);
  ps.move([0.5, 0.7]);
  ps.up();
  ps.down(edgeAt(ps.picked, "left"), 60);
  ps.move([0, 0.95]);
  ps.up();
  near(edgeAt(ps.picked, "left")[1], 1, 0.011);
});
test("what the hub keeps does not come under a hand", () => {
  const ps = make();
  ps.set([{ id: "a", x: 0, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 }]);
  ps.down([0, 0], 60);
  ps.move([1, 0]);
  ps.set([]);
  assert.equal(ps.up().x, 1);
});
test("가로 is the side across the picture, and a height the forks do not reach is said, not refused", () => {
  const p = { id: "a", x: 0, y: 0, deg: 0, deep: 1.8, wide: 0.6, high: 0.22 };
  const first = (q) => platformView(q, {}).mid.match(/data-size="(\w+)"/)[1];
  assert.equal(first(p), "deep");
  assert.equal(first({ ...p, deg: 90 }), "wide");
  assert.match(platformView(p, { max: 0.16 }).mid, /16 cm/);
  assert.doesNotMatch(platformView(p, { max: null }).mid, /warn/);
});
test("it is kept in map metres and radians and comes back the same", () => {
  const p = { id: "a", x: 1.25, y: -2, deg: -28.6, deep: 1.8, wide: 0.6, high: 0.12 };
  assert.deepEqual(asDrawn(JSON.parse(JSON.stringify(toKeep(p)))), p);
  assert.match(platformView(p, { failed: true }).mid, /저장하지 못해/);
  assert.match(platformView(p, {}).mid, /아직은 피해 다니기만/); // a hub that picks nothing up from one
  assert.match(platformView(p, { max: 0.16 }).mid, /이 위에 놓인 팔레트를 집을 수 있습니다/);
});
test("the hub is told of it as it reads it (tools/console_hub.py)", () => {
  const st = { epoch: 3 };
  const p = { id: "a", x: 0, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 };
  const put = hubRequest("platform_put", st, { platform: { map_id: "m", platform: toKeep(p) } });
  assert.deepEqual([put.t, put.map_id, put.platform.surface_m], ["platform_put", "m", 0.1]);
  const del = hubRequest("platform_del", st, { platform: { map_id: "m", id: "a" } });
  assert.deepEqual([del.t, del.map_id, del.id], ["platform_del", "m", "a"]);
});
test("one only pressed is not told again, and a second finger puts it back where it was", () => {
  const ps = make();
  const kept = [{ id: "a", x: 0, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 }];
  ps.set(kept);
  ps.down([0.1, 0], 60);
  assert.equal(ps.up(), null);
  ps.down([0.1, 0], 60);
  ps.move([2, 2]);
  assert.equal(ps.list[0].x, 1.9);
  ps.letgo();
  assert.deepEqual(ps.list, kept);
  assert.equal(ps.up(), null);
  ps.size("deep", 1e20);
  assert.equal(ps.picked.deep, 100);
});
test("what another page changed or removed meanwhile stands", () => {
  const was = { id: "a", x: 0, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 };
  assert.deepEqual(putOnto(was, { ...was, x: 2 }, { ...was, high: 0.2 }), { ...was, x: 2, high: 0.2 });
  assert.equal(putOnto(was, { ...was, x: 2 }, undefined), null);
  assert.deepEqual(putOnto(null, was, undefined), was);
});
test("a pallet stands on the platform its middle is over, as the truck's own scripts judge it", () => {
  const p = { id: "a", x: 0, y: 0, deg: 0, deep: 0.6, wide: 1.8, high: 0.12 };
  assert.equal(under([p], [-0.4, 0, 0], BOX)?.id, "a"); // its face still before the edge
  assert.equal(under([p], [-0.5, 0, 0], BOX), null);
  assert.equal(under([{ ...p, high: 0.01 }], [-0.2, 0, 0], BOX), null); // a board on the floor
});
test("a place on a platform is set square to it, its face within 8 cm of the edge the truck comes over", () => {
  for (const deg of [0, 30, -28.6, 117]) {
    const p = { id: "a", x: 2, y: -1, deg, deep: 0.6, wide: 1.8, high: 0.12 };
    for (const [from, half, side] of [[0, 0.3, 0.9], [90, 0.9, 0.3], [180, 0.3, 0.9], [-90, 0.9, 0.3]]) {
      const got = settle(p, [...outOf(p, [0.05, 0.05]), p.deg + from + 17], BOX);
      const c = Math.cos((from * Math.PI) / 180), s = Math.sin((from * Math.PI) / 180);
      const [a, b] = into(p, got);
      const lip = a * c + b * s + half;
      assert.ok(lip > 0.005 && lip < 0.08, `lip ${lip}`);
      assert.ok(Math.abs(b * c - a * s) <= Math.max(0, side - BOX.half) + 0.02);
      const off = (((got[2] - p.deg - from) % 360) + 540) % 360 - 180;
      assert.ok(Math.abs(off) < 0.11, `turn ${off}`);
      assert.ok(got[2] >= -180 && got[2] < 180.1);
      assert.deepEqual(settle(p, got, BOX), got); // again changes nothing
    }
  }
  const p = { id: "a", x: 0, y: 0, deg: 0, deep: 0.6, wide: 1.8, high: 0.12 };
  assert.deepEqual(settle(p, [-0.1, 0.88, 5], BOX), [-0.26, 0.673, 0]); // nor over the end of it
  const turned = { ...p, deg: 2 }, once = settle(turned, [-0.26, -0.86, 17], BOX);
  assert.deepEqual(settle(turned, once, BOX), once);
  const askew = { ...p, deg: 3 }, set = settle(askew, [-0.33, 0.72, 3], BOX);
  assert.deepEqual(settle(askew, set, BOX), set);
  const small = { ...p, deep: 0.18 };
  assert.equal(under([small], settle(small, [-0.09, 0, 0], BOX), BOX), small); // still over it
  assert.deepEqual(settle({ ...p, deep: 0.15 }, [-0.05, 0, 9], BOX), [-0.05, 0, 9]);
});
test("the card says what may be done on it once the truck can", () => {
  const p = { id: "a", x: 0, y: 0, deg: 0, deep: 0.6, wide: 1.8, high: 0.12 };
  assert.match(platformView(p, { max: 0.199, put: 0.15 }).mid, /집고, 이 위에 내려놓을 수/);
  assert.match(platformView(p, { max: 0.199, put: 0.1 }).mid, /집을 수 있습니다. 내려놓기는 높이 10 cm 까지만/);
  assert.match(platformView(p, { max: 0.199 }).mid, /내려놓기는 아직 바닥에만/);
  assert.match(platformView(p, { put: 0.15 }).mid, /이 위에 내려놓을 수 있습니다. 집기는 아직 바닥에서만/);
  assert.match(platformView(p, { max: 0.1, put: 0.08 }).mid, /warn.*집기는 높이 10 cm 까지, 내려놓기는 높이 8 cm 까지/);
});
test("the height is written where no marked place covers it", () => {
  const P = (x, y) => [x * 80, -y * 80];
  const at = [[0, 0], [0, 100], [150, 0]];
  assert.deepEqual(clearOf(at, [], P, 80), [0, 0]);
  assert.deepEqual(clearOf(at, [[-0.2, 0, 0]], P, 80), [0, 100]);
  assert.deepEqual(clearOf(at, [[5, 5, 0]], P, 80), [0, 0]);
});
