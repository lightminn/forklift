import assert from "node:assert/strict";
import { test } from "node:test";
import { besideOf, createPlaceKind, kindView, oppositeOf } from "../js/placekind.js";

const STEP = 0.05;
const rad = (d) => (d * Math.PI) / 180;
// the cells a built map has of a room's boxes [x0, x1, y0, y1], the boxes turned by ``deg`` about the origin
function cellsOf(boxes, deg = 0) {
  const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))];
  const out = new Map();
  for (const [x0, x1, y0, y1] of boxes) {
    const edge = [];
    for (let x = x0; x <= x1; x += 0.01) edge.push([x, y0], [x, y1]);
    for (let y = y0; y <= y1; y += 0.01) edge.push([x0, y], [x1, y]);
    for (const [x, y] of edge) {
      const [i, j] = [Math.floor((x * c - y * s) / STEP), Math.floor((x * s + y * c) / STEP)];
      out.set(`${i},${j}`, [(i + 0.5) * STEP, (j + 0.5) * STEP]);
    }
  }
  return [...out.values()];
}
const turned = ([x, y, a], deg) => { const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))]; return [x * c - y * s, x * s + y * c, a + deg]; };
const near = (v, want, by = 0.05) => assert.ok(v !== null && Math.abs(v - want) <= by, `${v} for ${want}`);

// tests/integration/test_narrow_aisle_hil.py's: the rack's faces at y 0.99, blocks of 1.77 m opposite at -0.99
const AISLE = (w, first = 2.6) => [[-3, 10, w / 2 + 0.645, w / 2 + 1], [first - 0.885, first + 0.885, -w / 2 - 1.2, -w / 2], [first + 2.655, first + 4.425, -w / 2 - 1.2, -w / 2], [-3.4, -3, -3, 2], [10, 10.4, -3, 2]];
// tests/integration/test_trailer_hil.py's: open at x 4, its end at 6.8655
const TRAILER = (wide) => [[4, 6.97, wide / 2, wide / 2 + 0.1], [4, 6.97, -wide / 2 - 0.1, -wide / 2], [6.8655, 6.97, -wide / 2, wide / 2], [-3.4, 8.4, 2.8, 3.2], [-3.4, 8.4, -3.2, -2.8], [8, 8.4, -2.8, 2.8], [-3.4, -3, -2.8, 2.8]];

test("the aisle is as wide as from the pallet to the blocks opposite, however the map lies and the place was marked", () => {
  for (const turn of [0, 27, 90, 153]) for (const off of [-4, 0, 4]) for (const w of [1.98, 2.12, 3.5]) {
    const cells = cellsOf(AISLE(w), turn);
    near(oppositeOf(cells, STEP, turned([2.6, w / 2, 90 + off], turn)), w, 0.08);
  }
});
test("with a gap opposite it is the blocks beside the gap", () => {
  near(oppositeOf(cellsOf(AISLE(1.98, 0.83)), STEP, [2.6, 0.99, 90]), 1.98, 0.05);
});
test("a post before the wall opposite counts where the truck backs, a single cell and a post aside do not", () => {
  const wall = [-3, 10, -3, -2.6], face = [-3, 10, 0.99, 1.4];
  near(oppositeOf(cellsOf([wall, face, [2.45, 2.75, -1.29, -0.99]]), STEP, [2.6, 0.99, 90]), 1.98);
  near(oppositeOf(cellsOf([wall, face, [2.55, 2.64, -1.29, -0.99]]), STEP, [2.6, 0.99, 90]), 1.98);
  near(oppositeOf(cellsOf([wall, face, [3.6, 3.9, -1.29, -0.99]]), STEP, [2.6, 0.99, 90]), 3.59);
  near(oppositeOf([...cellsOf([wall, face]), [2.625, -0.525]], STEP, [2.6, 0.99, 90]), 3.59);
});
test("what stands opposite the drop alone does not narrow the aisle the pallet is taken in", () => {
  const cells = cellsOf([[0, 4, -1.5, -0.99], [6, 10, -1.5, -0.99], [6.7, 7.4, -1, -0.61]]);
  near(chosen("aisle", cells, { pallet: [2, 0.99, 90], drop: [8, 0.99, 90] }).fields().aisle, 1.95);
  assert.ok(chosen("aisle", cells, { pallet: [2, 5, -90], drop: [8, 0.99, 90] }).fields().aisle < 1.8); // nothing is measured at the pallet: the drop's
});
test("back between the two places of the job before it is where that one was, and anywhere else on a wide floor", () => {
  const k = createPlaceKind();
  k.marked(inner, drop);
  assert.equal(k.kind, "wide");
  k.choose("trailer");
  k.begun([inner, drop]);
  k.clear();
  assert.equal(k.kind, "wide");
  k.marked([2.1, -1.4, 90], inner);
  assert.equal(k.kind, "trailer");
  k.choose("wide");
  k.marked(drop, inner);
  assert.equal(k.kind, "wide"); // the person's own
  k.clear();
  k.marked([3, -1.4, 90], inner);
  assert.equal(k.kind, "wide");
});
test("a width typed goes with the pallet when that is moved, and an emptied field is the map's again", () => {
  const cells = cellsOf([[0, 4, -1.5, -0.99], [6, 10, -2.5, -2]]);
  const k = chosen("aisle", cells, { pallet: [8, 0.99, 90], drop: [2, 0.99, 90] });
  k.type("aisle", 3);
  assert.deepEqual(k.fields(), { aisle: 3 });
  k.measure("m1", cells, STEP, { pallet: [8, 0.99, 90], drop: [3, 0.99, 90] });
  assert.deepEqual(k.fields(), { aisle: 3 });
  k.measure("m1", cells, STEP, { pallet: [2, 0.99, 90], drop: [3, 0.99, 90] });
  near(k.fields().aisle, 1.95);
  k.type("aisle", 2.5);
  k.type("aisle", null);
  near(k.fields().aisle, 1.95);
});
test("nothing opposite within four metres is no number", () => {
  assert.equal(oppositeOf(cellsOf([[-3, 10, 3, 3.2], [-3, 10, -4, -3.8]]), STEP, [2.6, 0.99, 90]), null);
  assert.equal(oppositeOf([], STEP, [2.6, 0.99, 90]), null);
});
test("a trailer's walls are measured from the pallet's middle line, each row, on both sides as the truck goes in", () => {
  for (const turn of [0, 27, 90, 153]) for (const off of [-4, 0, 4]) for (const wide of [1.35, 1.45]) for (const x of [6.27, 5.88, 5.48]) {
    const cells = cellsOf(TRAILER(wide), turn);
    const got = besideOf(cells, STEP, turned([x, 0.245, off], turn));
    assert.ok(got, `${turn} ${off} ${x}`);
    near(got[0], wide / 2 - 0.245, 0.06);
    near(got[1], wide / 2 + 0.245, 0.06);
  }
});
test("a place on the floor before the door has no walls beside it, nor one by a single wall", () => {
  assert.equal(besideOf(cellsOf(TRAILER(1.45)), STEP, [2, -1.4, -90]), null);
  assert.equal(besideOf(cellsOf([[-3, 10, 0.6, 0.8]]), STEP, [2, 0, 0]), null);
});

const drop = [2, -1.4, -90], inner = [6.27, 0.245, 0];
function chosen(kind, cells, places = { pallet: inner, drop }) {
  const k = createPlaceKind();
  k.choose(kind);
  k.measure("m1", cells, STEP, places);
  return k;
}
test("a wide floor tells the round nothing, whatever stands there", () => {
  const k = chosen("wide", cellsOf(TRAILER(1.45)));
  assert.deepEqual(k.fields(), {});
  assert.deepEqual(k.rules(), []);
});
test("a trailer: the walls of the place that is in it, and none of the one on the floor", () => {
  const out = chosen("trailer", cellsOf(TRAILER(1.45)));
  assert.deepEqual(Object.keys(out.fields()), ["beside"]);
  assert.equal(out.rules().length, 2);
  assert.deepEqual(Object.keys(chosen("trailer", cellsOf(TRAILER(1.45)), { pallet: drop, drop: inner }).fields()), ["drop_beside"]);
  assert.match(out.says(), /빈칸은 벽이 없는/);
});
test("the narrower of the two places is the aisle's", () => {
  const cells = cellsOf([[0, 4, -1.4, -1], [6, 10, -2.4, -2]]);
  const k = chosen("aisle", cells, { pallet: [2, 1, 90], drop: [8, 1, 90] });
  near(k.fields().aisle, 2.0, 0.06);
});
test("no wall on the map: it says so, there is no start without a number, and the typed one goes", () => {
  const k = chosen("aisle", []);
  assert.equal(k.fields(), null);
  assert.match(k.says(), /찾지 못했습니다.*적으세요/);
  k.type("aisle", 1.98);
  assert.deepEqual(k.fields(), { aisle: 1.98 });
  k.type("aisle", null);
  assert.equal(k.fields(), null);
  const t = chosen("trailer", []);
  assert.equal(t.fields(), null);
  assert.match(t.says(), /찾지 못했습니다.*적으세요/);
  t.type("pallet_left", 0.48);
  assert.deepEqual(t.fields(), { beside: [0.48, 3] }); // no wall told on the other side
  t.type("pallet_right", 0.97);
  assert.deepEqual(t.fields(), { beside: [0.48, 0.97] });
});
test("a typed number stands over the measured one, until its place is moved", () => {
  const cells = cellsOf(TRAILER(1.45));
  const k = chosen("trailer", cells);
  k.type("pallet_left", 0.5);
  k.measure("m1", cells, STEP, { pallet: inner, drop });
  assert.equal(k.fields().beside[0], 0.5);
  k.measure("m1", cells, STEP, { pallet: inner, drop: [2, -1.5, -90] });
  assert.equal(k.fields().beside[0], 0.5);
  k.measure("m1", cells, STEP, { pallet: [6.27, -0.245, 0], drop });
  near(k.fields().beside[0], 0.97, 0.06);
});
test("numbers the scripts do not take are brought to those they do, and it is said", () => {
  const k = chosen("aisle", []);
  k.type("aisle", 1.5);
  assert.deepEqual(k.fields(), { aisle: 1.7 });
  assert.match(k.says(), /1.7 m 보다 좁으면/);
  k.type("aisle", 5);
  assert.deepEqual(k.fields(), { aisle: 4 });
  k.type("aisle", Number.NaN);
  assert.equal(k.fields(), null);
});
test("a new job begins on a wide floor", () => {
  const k = chosen("trailer", cellsOf(TRAILER(1.45)));
  k.clear();
  assert.equal(k.kind, "wide");
  assert.equal(k.value("pallet_left"), null);
});
test("the choice: three buttons, numbers only for the round, and no trailer in the operating run with the reason said", () => {
  assert.equal(kindView("wide").match(/data-act="kind"/g).length, 3);
  assert.doesNotMatch(kindView("wide"), /data-gap|disabled|note/);
  assert.equal(kindView("aisle").match(/data-gap/g).length, 1);
  assert.equal(kindView("trailer").match(/data-gap/g).length, 4);
  const run = kindView("aisle", { run: true });
  assert.match(run, /data-kind="trailer"[^>]*disabled/);
  assert.match(run, /트레일러는 운용 모드로 아직 못 합니다/);
  assert.doesNotMatch(run, /data-gap/);
});
test("the operating run says the aisle's measured width only when it is too narrow to come round in, with the way to the round", () => {
  const tight = kindView("aisle", { run: true, aisle: 1.978 });
  assert.match(tight, /지도에서 잰 통로 폭이 1\.98 m 입니다/);
  assert.match(tight, /data-act="moveby" data-by="round"/);
  assert.match(kindView("aisle", { run: true, aisle: 2.45 }), /moveby/);
  for (const more of [{ run: true, aisle: 2.5 }, { run: true, aisle: null }, { run: true }, { aisle: 1.98 }]) assert.doesNotMatch(kindView("aisle", more), /moveby|잰 통로 폭/);
  assert.doesNotMatch(kindView("wide", { run: true, aisle: 1.98 }), /moveby|잰 통로 폭/);
});
