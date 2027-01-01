import test from "node:test";
import assert from "node:assert/strict";
import { hubRequest } from "../js/hub.js";
import { along, asDrawn, cameraWord, createPlatforms, drove, edgeAt, heldScan, inside, measured, into, outOf, overScan, platformView, scanAsk, scanWord, seeingWord, settle, toKeep, turnAt, under, wallAngle, putOnto } from "../js/platforms.js";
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
test("what the camera measured goes onto the map from where the truck stands", () => {
  const id = () => "new";
  const board = { front: [1.9, 0, 0], width_m: 0.8, surface_m: 0.031, parts: [[2.37, 0, 0, 0.94, 0.8]] };
  const [p, more] = measured(board, [1, 2, Math.PI / 2], [], null, id);
  assert.deepEqual([p, more], [{ id: "new", x: 1, y: 4.37, deg: 90, deep: 0.94, wide: 0.8, high: 0.03, measured: true }, undefined]);
  assert.equal(measured(board, [0, 0, Math.PI], [], null, id)[0].deg, -180);
});
test("one drawn there is measured anew, the picked one first, and one elsewhere is left", () => {
  const board = { front: [1.9, 0, 0], width_m: 0.8, surface_m: 0.03, parts: [[2.37, 0, 0, 0.94, 0.8]] };
  const there = { id: "a", x: 2.3, y: 0.1, deg: 4, deep: 0.8, wide: 0.7, high: 0.05 };
  const far = { id: "b", x: 6, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 };
  const ids = (list, picked) => measured(board, [0, 0, 0], list, picked, () => "new").map((p) => p.id);
  assert.deepEqual(ids([far, there], null), ["a"]);
  assert.deepEqual(ids([far], null), ["new"]);
  assert.deepEqual(ids([far, { ...there, wide: 0.1, deep: 0.1, x: 2.37, y: 0.55 }], "a"), ["a"]); // drawn beside it, and picked: that one is meant
  assert.deepEqual(ids([there, far], "b"), ["a"]);
  assert.deepEqual(ids([far], "b"), ["new"]); // the one measured before this one is still picked: it stays on the map
});
test("a board with a step is two, and a far end not seen keeps the depth it was drawn with", () => {
  const step = { front: [1.5, 0, 0], width_m: 0.8, surface_m: 0.03, parts: [[1.9, 0, 0, 0.8, 0.8], [2.4, 0.2, 0, 0.2, 0.4]] };
  let n = 0;
  const id = () => `n${(n += 1)}`;
  assert.deepEqual(measured(step, [0, 0, 0], [{ id: "a", x: 1.9, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 }], null, id).map((p) => [p.id, p.x, p.deep, p.wide]), [["a", 1.9, 0.8, 0.8], ["n1", 2.4, 0.2, 0.4]]);
  const front = { front: [1.5, 0, 0], width_m: 0.8, surface_m: 0.03, parts: [] };
  const deep = (list) => measured(front, [0, 0, 0], list, null, id).map((p) => [p.x, p.deep])[0];
  assert.deepEqual(deep([]), [1.9, 0.8]); // as deep as it is wide, until it is measured
  assert.deepEqual(deep([{ id: "a", x: 1.9, y: 0, deg: 0, deep: 1.2, wide: 0.7, high: 0.1 }]), [2.1, 1.2]);
  assert.deepEqual(deep([{ id: "a", x: 1.9, y: 0, deg: 90, deep: 0.7, wide: 1.2, high: 0.1 }]), [2.1, 1.2]); // drawn from its other side
  const guessed = (got, list) => measured(got, [0, 0, 0], list, null, id)[0].unseen;
  assert.deepEqual(guessed(front, []), ["back"]); // that depth is a guess: marked, and kept off farther
  assert.equal(guessed(front, [{ id: "a", x: 1.9, y: 0, deg: 0, deep: 1.2, wide: 0.7, high: 0.1 }]), undefined); // a person's
  assert.deepEqual(guessed(front, [{ id: "a", x: 1.9, y: 0, deg: 0, deep: 1.2, wide: 0.7, high: 0.1, unseen: ["back"] }]), ["back"]);
  const turned = (unseen) => guessed(front, [{ id: "a", x: 1.9, y: 0, deg: 90, deep: 0.7, wide: 1.2, high: 0.1, unseen }]);
  assert.deepEqual(turned(["right"]), ["back"]); // its right is what lies farthest now
  assert.equal(turned(["left"]), undefined); // and how far it goes there was seen before
  assert.equal(guessed(step, []), undefined);
});
test("the camera is offered where it can be asked, once at a time, and what it could not do is said", () => {
  const acts = (camera) => (platformView(null, { camera }).side ?? []).map(([a]) => a);
  assert.deepEqual([acts(null), acts({}), acts({ busy: true })], [[], ["platsee"], []]);
  assert.match(platformView(null, { camera: { word: cameraWord("platform_not_seen"), warn: true } }).mid, /warn.*마주 서서/);
  assert.match(cameraWord("platform_not_seen:right"), /^플랫폼의 오른쪽 옆이 안 보입니다\. \[차가 돌면서 재기\]/);
  assert.match(cameraWord("platform_not_seen:left,right"), /^플랫폼의 양옆이 안 보입니다\./);
  assert.match(cameraWord("platform_not_seen:nothing"), /^앞에 플랫폼이 안 보입니다\./);
  assert.match(cameraWord("platform_not_seen:fit"), /^보이는 모양이 네모난 플랫폼과 잘 안 맞습니다\./);
  assert.equal(seeingWord({ looks: 2, lacks: ["left"] }), "카메라로 3번째 보는 중입니다. 앞에서는 플랫폼의 왼쪽 옆이 안 보였습니다.");
  assert.match(seeingWord(null), /재는 중입니다/);
  assert.match(platformView(null, { camera: { busy: true, at: { looks: 1, lacks: ["fit"] } } }).mid, /2번째.*잘 안 맞았습니다/);
  assert.match(cameraWord("camera_not_open:x"), /카메라가 답하지/);
  assert.match(cameraWord("closed"), /재지 못했/);
});
test("a truck that stood keeps what was measured though its place on the map was put right by some cm; one that drove does not", () => {
  const st = (...counts) => ({ parts: { mt: { wheels: counts.map((count) => ({ count })) } } });
  assert.equal(drove(st(100, 200), st(930, -600), [0, 0, 0], [0.05, 0.02, 0.01]), false);
  assert.equal(drove(st(100, 200), st(4200, 4300), [0, 0, 0], [0, 0, 0]), true);
  assert.equal(drove(st(2147483647, 5), st(-2147483640, 5), null, null), false); // the count turns over
  for (const none of [st(null, 5), {}, null]) { // no count to go by: its place, past what is put right standing
    assert.equal(drove(none, none, [0, 0, 0], [0.05, 0, 0]), false);
    assert.equal(drove(none, none, [0, 0, 0], [0.2, 0, 0]), true);
    assert.equal(drove(none, none, [0, 0, 3.13], [0, 0, -3.13]), false);
    assert.equal(drove(none, none, [0, 0, 0], [0, 0, 0.1]), true);
  }
});
test("the camera measured it until a hand puts it elsewhere; its sizes set by hand leave it so", () => {
  const [p] = measured({ front: [1, 0, 0], width_m: 0.8, surface_m: 0.03 }, [0, 0, 0], [], null, () => "a");
  assert.equal(toKeep(p).measured, true);
  assert.deepEqual(toKeep(asDrawn(toKeep(p))), toKeep(p));
  const ps = make();
  const taken = (from, to) => { ps.set([{ ...p }]); ps.pick("a"); ps.down(from, 60); ps.move(to); return ps.up(); };
  const moved = taken([p.x, p.y], [p.x, p.y + 0.3]);
  assert.deepEqual([moved.y, "measured" in toKeep(moved)], [0.3, false]);
  assert.ok(!("measured" in toKeep(putOnto(asDrawn(toKeep(p)), moved, asDrawn(toKeep(p)))))); // what another page kept of it meanwhile
  ps.set([{ ...p }]);
  ps.pick("a");
  assert.equal(toKeep(ps.size("deep", 1.1)).measured, true);
  assert.ok(!("measured" in toKeep({ ...p, measured: undefined })));
});
test("a place on a platform goes along with it", () => {
  const was = { id: "a", x: 2, y: 1, deg: 0, deep: 1, wide: 0.8, high: 0.05 };
  const box = { half: 0.15, deep: 0.3 }, near = (got, want) => got.forEach((v, i) => assert.ok(Math.abs(v - want[i]) < 0.011, `${got} ${want}`));
  const place = [1.55, 1.1, 0];
  near(along(was, was, place, box), place);
  near(along(was, { ...was, x: 2.3, y: 0.8 }, place, box), [1.85, 0.9, 0]);
  near(along(was, { ...was, deg: 10 }, place, box), [2 - 0.45 * Math.cos(Math.PI / 18) - 0.1 * Math.sin(Math.PI / 18), 1 - 0.45 * Math.sin(Math.PI / 18) + 0.1 * Math.cos(Math.PI / 18), 10]);
  for (const deg of [90, 180, -90]) near(along(was, { ...was, deg, deep: deg === 180 ? 1 : 0.8, wide: deg === 180 ? 0.8 : 1 }, place, box), place); // another side of it named its front
});
test("a side the camera never saw stays marked until a person sets it", () => {
  const kept = { id: "a", pose: [2, 1, 0], depth_m: 1, width_m: 0.8, surface_m: 0.03, unseen: ["back", "left"] };
  assert.deepEqual(toKeep(asDrawn(kept)), kept);
  assert.ok(!("unseen" in toKeep(asDrawn({ ...kept, unseen: undefined }))));
  const ps = make();
  ps.set([asDrawn(kept)]);
  ps.pick("a");
  ps.down([2.5, 1], 60); // its back edge
  ps.move([2.7, 1]);
  const p = ps.up();
  assert.deepEqual([p.unseen, p.deep], [["left"], 1.2]);
  assert.deepEqual(putOnto(asDrawn(kept), p, asDrawn(kept)).unseen, ["left"]);
  assert.deepEqual(ps.size("wide", 0.7).unseen, []);
  assert.ok(!("unseen" in toKeep(ps.picked)));
  assert.match(platformView(asDrawn(kept), {}).mid, /점선.*추정/);
  assert.doesNotMatch(platformView(ps.picked, {}).mid, /추정/);
});
test("the truck is sent round a platform with one press, and only stopped while it goes", () => {
  const acts = (p, scan) => { const v = platformView(p, { camera: {}, scan }); return [v.go?.act, ...(v.side ?? []).map(([a]) => a)].filter(Boolean); };
  const p = { id: "a", x: 0, y: 0, deg: 0, deep: 1, wide: 1, high: 0.1 };
  assert.deepEqual(acts(null, {}), ["platdone", "platsee", "platround"]);
  assert.deepEqual(acts(p, {}), ["platdone", "platsee", "platround", "platdel"]);
  assert.deepEqual(acts(null, { spot: true }), ["platnospot"]);
  assert.deepEqual(acts(p, { running: true, looks: 2 }), ["platstop"]);
  assert.match(platformView(p, { camera: {}, scan: { running: true, looks: 2 } }).text, /2곳에서/);
  assert.deepEqual(acts(p, null), ["platdone", "platsee", "platdel"]);
});
test("how going round ended is said", () => {
  const cut = platformView(null, { scan: { running: true, cut: true, looks: 2 } });
  assert.deepEqual([cut.title, cut.side[0][0], cut.tone], ["차와 잠깐 끊겨 기다리고 있습니다", "platstop", undefined]);
  assert.deepEqual([heldScan({ setter: "hwday-drive-12", waiting: { press: true } }), heldScan({ setter: "page-1", waiting: { press: true } }), heldScan({ setter: "hwday-drive-12", waiting: null }), heldScan(null)],
    [true, false, false, false]); // [이어 가기] here never sets another drive going
  const held = platformView(null, { scan: { running: true, press: true, looks: 2 } }); // over 10 s unwatched: a person's press, as on any drive
  assert.deepEqual([held.go.act, held.go.moves, held.side[0][0]], ["spoton", true, "platstop"]);
  assert.match(scanWord({ ok: true, unseen: [] }).word, /사방을/);
  assert.match(scanWord({ ok: true, unseen: ["back"] }).word, /점선/);
  const no = scanWord({ ok: false, why: "찍은 곳에서 플랫폼을 못 찾음", unseen: [] });
  assert.ok(no.warn && no.word.includes("못 찾음") && !no.word.includes("그려"));
  assert.match(scanWord({ ok: false, why: "그만두었습니다", drawn: true }).word, /본 만큼 그려/);
  assert.deepEqual(scanAsk({ id: "a-2", x: 1, y: 2 }, null, [], () => "new"), { id: "a", at: [1, 2] });
  assert.equal(scanAsk({ id: "a-4", x: 1, y: 2 }, null, [], () => "new").id, "a");
  assert.deepEqual([{ gone: true }, { pick: "place" }, { pick: null }].map(overScan), [true, true, false]);
  assert.deepEqual(scanAsk(null, [3, 4], [], () => "new"), { id: "new", at: [3, 4] });
  assert.deepEqual(scanAsk(null, [0.1, 0], [{ id: "b", x: 0, y: 0, deg: 0, deep: 1, wide: 1 }], () => "new"), { id: "b", at: [0.1, 0] });
});
