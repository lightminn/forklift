// The map that grows on the screen while the truck looks round: every scan laid where the vehicle placed it, the floor its
// beams crossed and the walls they ended on. Only a picture of this page: a reload begins it again, nothing drives by it.
// The vehicle places a scan by its wheels, whose heading is off by degrees a metre on the real truck. So each scan is first
// turned and moved onto the walls drawn already (``fix``, the wheels' frame to the picture's; the truck is drawn by it too,
// its own place is not changed); one that fits nowhere is not laid. What no scan saw for keepS fades and goes.
// Pure but for image(), which needs a canvas.

const HIT = 3, WALL = 3, TOP = 12, LOW = -10;
const POINTS = 220; // of a scan, to look for its place with
const FITS = 0.6; // the share of them on a wall, a cell off counting less: below it the place is not believed
// what a look as far away as is looked must bring over the last place, as a share: the wheels hold the way along a bare wall,
// and little of the turn, which is what they have wrong
const HOLD = 0.05;
const TURN = 0.01;
const BLOCK = 6; // cells: how near to what was seen a point counts for the place
const STRAY = 5; // hit so many times less than a wall beside it: the same wall, a beam a cell off
const SWEEP_S = 0.1; // one turn of the scanner, its beams one after another: the truck goes on meanwhile
const TURNS = 0.3; // rad/s: turning faster, a scan is not straightened well enough to redraw a wall; it fills only what nobody saw yet
const LOST_S = 6; // no scan fitted for so long (the truck was carried, or all it saw is gone): begun again
const NEAR = [[0, 0, 1], [1, 0, 0.7], [-1, 0, 0.7], [0, 1, 0.7], [0, -1, 0.7], [1, 1, 0.5], [1, -1, 0.5], [-1, 1, 0.5], [-1, -1, 0.5],
  [2, 0, 0.25], [-2, 0, 0.25], [0, 2, 0.25], [0, -2, 0.25]];
// where it is looked for round the last place: [turn, step, move, step] (rad, m), the second when the first finds none
const LOOK = [[0.07, 0.0175, 0.15, 0.05], [0.35, 0.0175, 0.4, 0.1]];

// how far the scanner went on during the sweep, in its own frame, from the scan before ([x, y, yaw], seconds)
export function driftOf(was, wasS, is, isS) {
  const dt = isS - wasS;
  if (!was || !(dt > 0.02 && dt < 0.5)) return [0, 0, 0];
  const [c, s, k] = [Math.cos(was[2]), Math.sin(was[2]), SWEEP_S / dt];
  const [dx, dy, da] = [is[0] - was[0], is[1] - was[1], is[2] - was[2]];
  return [(dx * c + dy * s) * k, (dy * c - dx * s) * k, Math.atan2(Math.sin(da), Math.cos(da)) * k];
}
// a scan's ends as [x0, y0, x1, y1, ...] with the scanner at ``at``, each beam from where the scanner was by then
export function scanEnds(head, ranges, at, drift, every = 1) {
  const out = [];
  for (let k = 0; k < ranges.length; k += every) {
    if (!Number.isFinite(ranges[k]) || ranges[k] <= 0) continue;
    const f = k / ranges.length;
    const [x, y, a] = over(at, [drift[0] * f, drift[1] * f, drift[2] * f]);
    const b = a + head.angle_min_rad + k * head.angle_increment_rad;
    out.push(x + ranges[k] * Math.cos(b), y + ranges[k] * Math.sin(b));
  }
  return out;
}

const over = (f, [x, y, a]) => { // the pose f * p
  const [c, s] = [Math.cos(f[2]), Math.sin(f[2])];
  return [f[0] + x * c - y * s, f[1] + x * s + y * c, f[2] + a];
};

export function createScanMap({ size = 800, res = 0.05, keepS = 40 } = {}) {
  const score = new Int8Array(size * size); // 0 not seen, below it floor, WALL and more a wall
  const hit = new Uint16Array(size * size); // how often a beam ended there
  const seenS = new Float32Array(size * size); // when each cell was seen last
  let clock = 0;
  let origin = null; // of cell (0, 0): the first scan in the middle
  let box = null; // seen cells: i0 j0 i1 j1
  let stamp = 0;
  let image = null;
  let drawn = -1;
  let drawnS = 0;
  let drawnIn = ""; // its colours

  let fix = [0, 0, 0];
  let fittedS = null; // when a scan was laid last
  const blocks = Math.ceil(size / BLOCK);
  const seenBlock = new Uint8Array(blocks * blocks);
  const field = new Float32Array(size * size); // how near a wall is, 0..1
  let fielded = [];
  const cell = (x, y) => [Math.floor((x - origin[0]) / res), Math.floor((y - origin[1]) / res)];

  function beam(x0, y0, a, r, tS, hits, bent) {
    const [c, s] = [Math.cos(a), Math.sin(a)];
    let last = -1;
    for (let d = 0; d < r - res; d += res) {
      const [i, j] = cell(x0 + d * c, y0 + d * s);
      if (i < 0 || j < 0 || i >= size || j >= size) return;
      const at = j * size + i;
      if (bent && score[at] >= WALL) return; // behind a wall it has nothing to say
      if (at !== last && score[at] > LOW && !(bent && score[at] !== 0)) score[at] -= 1;
      if (score[at] === 0) score[at] = -1; // seen
      if (!bent || score[at] < 0) seenS[at] = tS;
      last = at;
    }
    const [i, j] = cell(x0 + r * c, y0 + r * s);
    if (i < 0 || j < 0 || i >= size || j >= size) return;
    hits.push(j * size + i);
    box = box === null ? [i, j, i, j] : [Math.min(box[0], i), Math.min(box[1], j), Math.max(box[2], i), Math.max(box[3], j)];
  }

  function isWall(at) {
    if (score[at] < WALL) return false;
    const few = hit[at] * STRAY;
    for (const b of [-size - 1, -size, -size + 1, -1, 1, size - 1, size, size + 1]) if (hit[at + b] > few && score[at + b] >= WALL) return false;
    return true;
  }
  const drawnWall = (at) => field[at] > 0 || score[at] < -2;
  function drawField() {
    for (const at of fielded) field[at] = 0;
    fielded = [];
    seenBlock.fill(0);
    if (box === null) return 0;
    let walls = 0;
    for (let j = Math.max(2, box[1]); j <= Math.min(size - 3, box[3]); j += 1) {
      for (let i = Math.max(2, box[0]); i <= Math.min(size - 3, box[2]); i += 1) {
        if (score[j * size + i] !== 0) seenBlock[Math.floor(j / BLOCK) * blocks + Math.floor(i / BLOCK)] = 1;
        if (!isWall(j * size + i)) continue;
        walls += 1;
        for (const [a, b, v] of NEAR) {
          const at = (j + b) * size + i + a;
          if (field[at] === 0) fielded.push(at);
          if (v > field[at]) field[at] = v;
        }
      }
    }
    return walls;
  }
  // the share of the points (scanner's frame) that lie on walls with the scanner at ``p``
  function fit(pts, [x, y, a]) {
    const [c, s] = [Math.cos(a) / res, Math.sin(a) / res];
    const [u, v] = [(x - origin[0]) / res, (y - origin[1]) / res];
    let sum = 0;
    for (let k = 0; k < pts.length; k += 2) {
      const i = Math.floor(u + pts[k] * c - pts[k + 1] * s);
      const j = Math.floor(v + pts[k] * s + pts[k + 1] * c);
      if (i >= 0 && j >= 0 && i < size && j < size) sum += field[j * size + i];
    }
    return (2 * sum) / pts.length;
  }
  // the points that fall where something was seen already: a wall seen for the first time says nothing of the place, and
  // counted as a miss it would hold the truck back (a long corridor)
  function known(pts, [x, y, a]) {
    const [c, s] = [Math.cos(a) / res, Math.sin(a) / res];
    const [u, v] = [(x - origin[0]) / res, (y - origin[1]) / res];
    const out = [];
    for (let k = 0; k < pts.length; k += 2) {
      const i = Math.floor((u + pts[k] * c - pts[k + 1] * s) / BLOCK);
      const j = Math.floor((v + pts[k] * s + pts[k + 1] * c) / BLOCK);
      if (i >= 0 && j >= 0 && i < blocks && j < blocks && seenBlock[j * blocks + i]) out.push(pts[k], pts[k + 1]);
    }
    return out;
  }
  // the scanner's place on the picture, from ``guess``; null: it fits nowhere near
  function placed(all, guess) {
    const pts = known(all, guess);
    if (pts.length < 60) return guess; // too little of it was seen before
    for (const [turn, dt, move, dm] of LOOK) {
      let best = { v: -1, p: guess };
      const look = (p) => { // of two that fit alike (along a bare wall) the nearer one
        const v = fit(pts, p) - (TURN * Math.abs(p[2] - guess[2]) / turn + HOLD * Math.hypot(p[0] - guess[0], p[1] - guess[1]) / move);
        if (v > best.v) best = { v, p };
      };
      const n = Math.round(turn / dt);
      const m = Math.round(move / dm);
      for (let t = -n; t <= n; t += 1) {
        for (let a = -m; a <= m; a += 1) for (let b = -m; b <= m; b += 1) look([guess[0] + a * dm, guess[1] + b * dm, guess[2] + t * dt]);
      }
      for (let k = 1; k <= 3; k += 1) { // finer round the best
        const [p, q, w] = [best.p, dm / 2 ** k, dt / 2 ** k];
        for (let t = -1; t <= 1; t += 1) for (let a = -1; a <= 1; a += 1) for (let b = -1; b <= 1; b += 1) look([p[0] + a * q, p[1] + b * q, p[2] + t * w]);
      }
      if (fit(pts, best.p) >= FITS) return best.p;
    }
    return null;
  }

  return {
    // a pose of the vehicle's (x, y, yaw) where the picture has it
    place: (p) => over(fix, p),
    get fix() { return fix; },
    // head: the scan's (pose of the scanner, angle_min_rad, angle_increment_rad, count); ranges with NaN for no return
    add(head, ranges, tS = 0, drift = [0, 0, 0]) {
      clock = tS;
      const said = [head.pose.x_m, head.pose.y_m, head.pose.yaw_rad];
      let at0 = over(fix, said);
      const every = Math.max(1, Math.floor(ranges.length / POINTS));
      const pts = scanEnds(head, ranges, [0, 0, 0], drift, every);
      if (pts.length === 0) return false;
      const enough = pts.length >= 60; // too few ends tell no place: laid where the last one was, and no proof of it
      const [i0, j0] = origin === null ? [-1, -1] : cell(at0[0], at0[1]);
      let anew = i0 < 0 || j0 < 0 || i0 >= size || j0 >= size; // the first, or driven off the picture
      if (!anew && enough && drawField() >= 30) {
        const p = placed(pts, at0);
        if (p === null && tS - fittedS < LOST_S) return false;
        if (p === null) anew = true;
        else {
          at0 = p;
          const a = p[2] - said[2];
          fix = [p[0] - said[0] * Math.cos(a) + said[1] * Math.sin(a), p[1] - said[0] * Math.sin(a) - said[1] * Math.cos(a), a];
        }
      }
      if (anew) { // from here, where the wheels have it
        score.fill(0);
        hit.fill(0);
        box = null;
        fix = [0, 0, 0];
        at0 = said;
        origin = [said[0] - (size * res) / 2, said[1] - (size * res) / 2];
      }
      if (anew || enough) fittedS = tS;
      const bent = Math.abs(drift[2]) > TURNS * SWEEP_S;
      const hits = [];
      for (let k = 0; k < ranges.length; k += 1) {
        const r = ranges[k];
        if (!Number.isFinite(r) || r <= 0) continue;
        // up to the next beam on the same wall there is wall and floor too: no gaps between far beams
        const on = Math.abs(ranges[k + 1] - r) < 0.15 ? ranges[k + 1] - r : 0;
        const parts = on === 0 && ranges[k + 1] !== r ? 1 : Math.max(1, Math.ceil((r * Math.abs(head.angle_increment_rad)) / res));
        const [x0, y0, yaw] = over(at0, drift.map((v) => (v * k) / ranges.length));
        for (let p = 0; p < parts; p += 1) beam(x0, y0, yaw + head.angle_min_rad + (k + p / parts) * head.angle_increment_rad, r + (on * p) / parts, tS, hits, bent);
      }
      for (const at of new Set(hits)) {
        if (bent && drawnWall(at)) continue; // that wall is there already, straight
        hit[at] = score[at] > 0 ? Math.min(65535, hit[at] + 1) : 1;
        score[at] = bent ? WALL : Math.min(TOP, Math.max(score[at], 0) + HIT);
        seenS[at] = tS;
      }
      stamp += 1;
      return true;
    },
    get empty() { return box === null; },
    // the floor seen so far, m²
    get seenM2() {
      let n = 0;
      for (const v of score) n += v < 0 ? 1 : 0;
      return n * res * res;
    },
    at(x, y) {
      if (!origin) return "unseen";
      const [i, j] = cell(x, y);
      const v = i < 0 || j < 0 || i >= size || j >= size ? 0 : score[j * size + i];
      return v === 0 ? "unseen" : isWall(j * size + i) ? "wall" : v > 0 ? "unseen" : "floor";
    },
    // what was seen, to the next metre, as a grid's head (mapview.js contentBounds)
    get head() {
      if (box === null) return null;
      const lo = [0, 1].map((k) => Math.floor(origin[k] + box[k] * res));
      const hi = [0, 1].map((k) => Math.ceil(origin[k] + (box[k + 2] + 1) * res));
      return { origin_m: lo, width: hi[0] - lo[0], height: hi[1] - lo[1], resolution_m: 1 };
    },
    // the whole square as a picture, y up; {canvas, x, y (its top left, m), m (its side, m)}
    image(make, floor, wall, tS = clock) {
      image ??= make(size, size);
      if (drawn !== stamp || tS - drawnS > 1 || drawnIn !== `${floor}`) { // with no scan coming it fades all the same
        drawn = stamp;
        drawnIn = `${floor}`;
        drawnS = clock = Math.max(clock, tS);
        const c = image.getContext("2d");
        const im = c.createImageData(size, size);
        const px = new Uint32Array(im.data.buffer);
        const [f, w] = [floor, wall].map(([r, g, b]) => (b << 16) | (g << 8) | r);
        box = null;
        for (let j = 0; j < size; j += 1) {
          const row = (size - 1 - j) * size;
          for (let i = 0; i < size; i += 1) {
            const at = j * size + i;
            if (score[at] === 0 || score[at] > 0 && !isWall(at)) continue;
            const left = Math.min(1, 2 - (clock - seenS[at]) / keepS); // whole for keepS, gone after twice that
            if (left <= 0) {
              score[at] = hit[at] = 0;
              continue;
            }
            px[row + i] = ((Math.round(255 * left) << 24) | (score[at] > 0 ? w : f)) >>> 0;
            box = box === null ? [i, j, i, j] : [Math.min(box[0], i), Math.min(box[1], j), Math.max(box[2], i), Math.max(box[3], j)];
          }
        }
        c.putImageData(im, 0, 0);
      }
      return { canvas: image, x: origin[0], y: origin[1] + size * res, m: size * res };
    },
  };
}
