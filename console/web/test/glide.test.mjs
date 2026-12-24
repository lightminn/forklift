import test from "node:test";
import assert from "node:assert/strict";
import { AHEAD_MS, createGlide, createPlacing, over } from "../js/glide.js";
import { createMapView, easeView } from "../js/mapview.js";

const V = 1.2;
const W = 0.5;
const truth = (t) => [(V / W) * Math.sin(W * t), (V / W) * (1 - Math.cos(W * t)), W * t]; // t: s
const far = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

test("between two words the truck is drawn where it is by then, with no jump at a word", () => {
  const g = createGlide();
  let was = null;
  let worst = 0;
  let step = 0;
  for (let ms = 0; ms < 5000; ms += 1) {
    if (ms % 105 === 30) g.feed(truth((ms - 30) / 1000), 7 + (ms - 30) / 1000, 1e6 + ms - 28 + (ms % 7), { speed: V, odometry: "a" }); // 0–6 ms of the way here
    if (ms % 16 || !g.known) continue;
    const p = g.at(1e6 + ms);
    if (ms > 1000) worst = Math.max(worst, far(p, truth((ms + 0) / 1000)));
    if (ms > 1000) step = Math.max(step, far(p, was));
    was = p;
  }
  assert.ok(worst < 0.05, `off by ${worst} m`);
  assert.ok(step < 0.03, `a step of ${step} m`); // 1.2 m/s is 1.9 cm a frame; a word at a time it was 12 cm
});

test("with no new word it stops, and it stands where it stands", () => {
  const g = createGlide();
  g.feed([0, 0, 0], 1, 1000, { speed: 1 });
  g.feed([0.1, 0, 0], 1.1, 1100, { speed: 1 });
  assert.ok(Math.abs(g.at(1100 + AHEAD_MS)[0] - 0.4) < 0.02);
  assert.ok(Math.abs(g.at(9000)[0] - 0.4) < 1e-6);
  g.feed([0.1, 0, 0], 9, 9000, { speed: 0 });
  assert.ok(far(g.at(9700), [0.1, 0]) < 1e-3);
});

test("a new placing is taken in over some frames, another odometry at once", () => {
  const g = createGlide();
  g.feed([2, 0, 0], 1, 1000, { speed: 0, odometry: "a" });
  g.put([0.3, 0, 0.1], 1010);
  assert.ok(far(g.at(1010), [2, 0]) < 1e-9);
  assert.ok(far(g.at(1600), over([0.3, 0, 0.1], [2, 0, 0])) < 1e-3);
  g.feed([0, 0, 0], 2, 2000, { odometry: "b" });
  assert.ok(far(g.at(2000), [0.3, 0]) < 1e-9);
});

test("the placing is told from the wheels' pose the client had, whichever of late that was", () => {
  const at = createPlacing();
  const real = [3, -1, 0.4];
  const wheel = (k) => [0.12 * k, 0, 0.02 * k];
  for (let k = 0; k < 3; k += 1) at.wheels([0, 0, 0], "a");
  assert.ok(far(at.word(over(real, [0, 0, 0])), real) < 1e-9);
  let k = 0;
  for (; k < 20; k += 1) {
    at.wheels(wheel(k), "a");
    if (k % 5 === 4) assert.ok(far(at.word(over(real, wheel(k - 2))), real) < 1e-9); // two poses under way
  }
  const next = [3.1, -1, 0.42];
  at.wheels(wheel(20), "a");
  assert.ok(far(at.word(over(next, wheel(18))), next) < 1e-9); // put right on the way: the same way under way
  at.wheels([0, 0, 0], "b");
  assert.equal(at.word(over(next, wheel(18))), null); // the wheels began anew: the old word places nothing
  assert.equal(at.word(null), null);
  const two = createPlacing(); // a goal ends: for a state or two the page is given the place told before it
  two.wheels([0, 0, 0], "a");
  two.word([0, 0, 0], [[0, 0, 0], undefined]);
  two.wheels([3, 0, 0], "a");
  assert.ok(far(over(two.word([3, 0, 0], [[0, 0, 0], [3, 0, 0]]), [3, 0, 0]), [3, 0]) < 1e-9);
  two.wheels([3, 0, 0], "a");
  assert.ok(far(over(two.word([0, 0, 0], [[0, 0, 0], null]), [3, 0, 0]), [3, 0]) < 1e-9);
  for (let n = 0; n < 40; n += 1) { two.wheels([3.5, 0, 0], "a"); two.word([0, 0, 0], [[0, 0, 0], null]); } // the client is gone, a hand drives on
  assert.ok(far(over(two.word([0, 0, 0]), [3.5, 0, 0]), [3.5, 0]) < 1e-9);
  const late = createPlacing(); // two under way, then one, just as it stops and is put right
  for (let n = 0; n < 20; n += 1) { late.wheels([0.1 * n, 0, 0], "a"); if (n > 1) late.word([0.1 * (n - 2), 0, 0]); }
  let to = null;
  for (let n = 0; n < 17; n += 1) { late.wheels([1.9, 0, 0], "a"); to = late.word([1.95, 0, 0]); }
  assert.ok(far(over(to, [1.9, 0, 0]), [1.95, 0]) < 1e-9);
});

test("the view goes over to a wider picture bit by bit, and seldom", () => {
  const v = createMapView();
  easeView(v, { x0: 0, y0: 0, w: 8, h: 5 }, 800, 500, 0);
  let [moves, was, step] = [0, v.scale, 0];
  for (let ms = 0; ms < 5000; ms += 16) { // a metre a second wider
    easeView(v, { x0: 0, y0: 0, w: 8 + Math.floor(ms / 1000), h: 5 }, 800, 500, ms);
    if (v.ease?.at === ms) moves += 1;
    step = Math.max(step, Math.abs(v.scale / was - 1));
    was = v.scale;
  }
  assert.equal(moves, 2);
  assert.ok(step < 0.03);
  assert.ok(v.scale * 12 < 800);
  easeView(v, { x0: 0, y0: 0, w: 40, h: 30 }, 800, 500, 6000);
  easeView(v, { x0: 0, y0: 0, w: 4, h: 3 }, 800, 500, 7000); // much smaller again
  easeView(v, { x0: 0, y0: 0, w: 4, h: 3 }, 800, 500, 7300);
  assert.ok(v.scale > 60);
});

test("a truck alone, with nothing seen yet, stays on the screen", () => {
  const v = createMapView();
  let moves = 0;
  for (let ms = 0; ms < 20000; ms += 16) {
    const x = ms / 1000;
    easeView(v, { x0: x - 1, y0: -1, w: 2, h: 2 }, 600, 600, ms);
    if (v.ease?.at === ms) moves += 1;
    assert.ok(Math.abs(x - v.cx) * v.scale < 300, `out at ${ms}`);
  }
  assert.ok(moves < 17, `${moves}`);
});

test("under a finger the view stands, and another picture is fitted at once", () => {
  const v = createMapView();
  const [near, far] = [{ x0: 0, y0: 0, w: 8, h: 5 }, { x0: 0, y0: 0, w: 12, h: 5 }];
  easeView(v, near, 800, 500, 0, { of: "seen" });
  const was = v.scale;
  easeView(v, far, 800, 500, 16, { of: "seen", held: true });
  easeView(v, far, 800, 500, 900, { of: "seen", held: true });
  assert.equal(v.scale, was);
  easeView(v, far, 800, 500, 916, { of: "seen" });
  easeView(v, far, 800, 500, 1000, { of: "seen" });
  const mid = v.scale;
  assert.ok(mid < was);
  easeView(v, far, 800, 500, 2000, { of: "seen", held: true });
  assert.equal(v.scale, mid);
  easeView(v, far, 800, 500, 2016, { of: "seen" });
  assert.ok(Math.abs(v.scale / mid - 1) < 0.02); // on from where it stood
  easeView(v, { x0: -4, y0: -5, w: 16, h: 10 }, 800, 500, 2100, { of: "map" });
  assert.ok(Math.abs(v.scale - 46) < 1e-9);
  assert.equal(v.ease, null);
});
