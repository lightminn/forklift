import { test } from "node:test";
import assert from "node:assert/strict";
import { gridImage, safeCall } from "../js/gridimage.js";

function canvasDouble(w, h) {
  const rects = [];
  let fill = null;
  return {
    w, h, rects, made: 1,
    getContext: () => ({
      set fillStyle(v) { fill = v; },
      get fillStyle() { return fill; },
      fillRect: (x, y, rw, rh) => rects.push([x, y, rw, rh, fill]),
    }),
  };
}

const grid = () => ({
  head: { width: 3, height: 2, resolution_m: 0.1 },
  cells: new Uint8Array([1, 0, 0, 0, 0, 2]), // rows of y: (0,0) free, (2,1) occupied
});

test("one pixel per cell, rows flipped so y points up", () => {
  const img = gridImage(grid(), { free: "F", occupied: "O" }, canvasDouble);
  assert.equal(img.w, 3);
  assert.equal(img.h, 2);
  assert.deepEqual(img.rects, [[0, 1, 1, 1, "F"], [2, 0, 1, 1, "O"]]);
});

test("built once per grid object and colours, rebuilt for a new grid", () => {
  let made = 0;
  const make = (w, h) => { made += 1; return canvasDouble(w, h); };
  const g = grid();
  const a = gridImage(g, { free: "F", occupied: "O" }, make);
  assert.equal(gridImage(g, { free: "F", occupied: "O" }, make), a);
  assert.equal(made, 1);
  gridImage(g, { free: "F2", occupied: "O" }, make); // a theme change repaints
  gridImage(grid(), { free: "F2", occupied: "O" }, make);
  assert.equal(made, 3);
});

test("safeCall keeps a throwing draw inside the frame", () => {
  assert.deepEqual(safeCall(() => {}), { ok: true, error: null });
  const r = safeCall(() => { throw new Error("bad cells"); });
  assert.equal(r.ok, false);
  assert.equal(r.error, "bad cells");
});
