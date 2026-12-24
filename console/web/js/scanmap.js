// The map that grows on the screen while the truck looks round: every scan laid where the vehicle placed it, the floor its
// beams crossed and the walls they ended on. Only a picture of this page: a reload begins it again, nothing drives by it.
// A wall no scan sees again fades in a few seconds: the wheels' error would leave two of each.
// Pure but for image(), which needs a canvas.

const HIT = 3, WALL = 3, TOP = 12, LOW = -10;

export function createScanMap({ size = 800, res = 0.05 } = {}) {
  const score = new Int8Array(size * size); // 0 not seen, below it floor, WALL and more a wall
  let origin = null; // of cell (0, 0): the first scan in the middle
  let box = null; // seen cells: i0 j0 i1 j1
  let stamp = 0;
  let image = null;
  let drawn = -1;

  const cell = (x, y) => [Math.floor((x - origin[0]) / res), Math.floor((y - origin[1]) / res)];

  return {
    // head: the scan's (pose of the scanner, angle_min_rad, angle_increment_rad, count); ranges with NaN for no return
    add(head, ranges) {
      const { x_m: x0, y_m: y0, yaw_rad: yaw } = head.pose;
      origin ??= [x0 - (size * res) / 2, y0 - (size * res) / 2];
      const hits = [];
      for (let k = 0; k < ranges.length; k += 1) {
        const r = ranges[k];
        if (!Number.isFinite(r) || r <= 0) continue;
        const a = yaw + head.angle_min_rad + k * head.angle_increment_rad;
        const [c, s] = [Math.cos(a), Math.sin(a)];
        let last = -1;
        for (let d = 0; d < r - res; d += res) {
          const [i, j] = cell(x0 + d * c, y0 + d * s);
          if (i < 0 || j < 0 || i >= size || j >= size) break;
          const at = j * size + i;
          if (at !== last && score[at] > LOW) score[at] -= 1;
          if (score[at] === 0) score[at] = -1; // seen
          last = at;
        }
        const [i, j] = cell(x0 + r * c, y0 + r * s);
        if (i < 0 || j < 0 || i >= size || j >= size) continue;
        hits.push(j * size + i);
        box = box === null ? [i, j, i, j] : [Math.min(box[0], i), Math.min(box[1], j), Math.max(box[2], i), Math.max(box[3], j)];
      }
      for (const at of new Set(hits)) score[at] = Math.min(TOP, Math.max(score[at], 0) + HIT);
      stamp += 1;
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
      return v === 0 ? "unseen" : v >= WALL ? "wall" : "floor";
    },
    // what was seen, to the next metre, as a grid's head (mapview.js contentBounds)
    get head() {
      if (box === null) return null;
      const lo = [0, 1].map((k) => Math.floor(origin[k] + box[k] * res));
      const hi = [0, 1].map((k) => Math.ceil(origin[k] + (box[k + 2] + 1) * res));
      return { origin_m: lo, width: hi[0] - lo[0], height: hi[1] - lo[1], resolution_m: 1 };
    },
    // the whole square as a picture, y up; {canvas, x, y (its top left, m), m (its side, m)}
    image(make, floor, wall) {
      image ??= make(size, size);
      if (drawn !== stamp) {
        drawn = stamp;
        const c = image.getContext("2d");
        const im = c.createImageData(size, size);
        const px = new Uint32Array(im.data.buffer);
        const [f, w] = [floor, wall].map(([r, g, b]) => (0xff000000 | (b << 16) | (g << 8) | r) >>> 0);
        for (let j = 0; j < size; j += 1) {
          const row = (size - 1 - j) * size;
          for (let i = 0; i < size; i += 1) {
            const v = score[j * size + i];
            if (v !== 0) px[row + i] = v >= WALL ? w : f;
          }
        }
        c.putImageData(im, 0, 0);
      }
      return { canvas: image, x: origin[0], y: origin[1] + size * res, m: size * res };
    },
  };
}
