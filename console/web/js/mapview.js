// Map view transform: CSS pixels per metre around a world centre. Display only.

const MIN_ZOOM = 0.25;
const MAX_ZOOM = 8;

export function createMapView() {
  // auto: the view keeps fitting the content until the operator pans or zooms it (or follows the truck)
  return { scale: null, fitScale: null, cx: 0, cy: 0, follow: false, fitted: false, auto: true };
}

// World rectangle worth showing: the grid (Isaac sends only the window around the truck), the pallets and
// destinations, the truck and the plan, and the operating A mission's adopted path with its corridor (refusal bundle
// 2: a reverse piece behind the start stays on screen, Codex impl r2 P2-1). Nothing known yet: a 14 x 9 m floor.
export function contentBounds(grid, targets, state, caseAView = null) {
  const xs = [];
  const ys = [];
  const add = (x, y, r = 0) => {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    xs.push(x - r, x + r);
    ys.push(y - r, y + r);
  };
  if (grid?.head) {
    const [x0, y0] = grid.head.origin_m ?? [0, 0];
    add(x0, y0);
    add(x0 + grid.head.width * grid.head.resolution_m, y0 + grid.head.height * grid.head.resolution_m);
  }
  for (const p of [...(targets?.pallets ?? []), ...(targets?.destinations ?? [])]) if (p.pose) add(p.pose.x_m, p.pose.y_m, 1);
  if (state?.pose) add(state.pose.x_m, state.pose.y_m, 1);
  // B-P2c: while the start is unknown, the start's candidates (base poses) are what is worth showing
  for (const c of state?.slam?.reloc?.candidates ?? []) add(c.base[0], c.base[1], 1);
  for (const [x, y] of state?.plan?.poses ?? []) add(x, y);
  if (Array.isArray(caseAView?.poses)) for (const [x, y] of caseAView.poses) add(x, y, 0.5);
  if (Array.isArray(caseAView?.corridor)) {
    const r = Number.isFinite(caseAView.half_m) ? caseAView.half_m : 0;
    for (const [x, y] of caseAView.corridor) add(x, y, r);
  }
  if (!xs.length) return { x0: 0, y0: 0, w: 14, h: 9 };
  const x0 = Math.min(...xs);
  const y0 = Math.min(...ys);
  return { x0, y0, w: Math.max(1, Math.max(...xs) - x0), h: Math.max(1, Math.max(...ys) - y0) };
}

// Called each draw: fit the content when not fitted yet or while the view is still fitting; a resized canvas
// keeps the zoom and the centre; a view the operator moved stays where it is.
export function syncView(v, b, w, h, margin = 0.04) {
  const key = `${b.x0},${b.y0},${b.w}x${b.h}`;
  const size = `${w}x${h}`;
  if (!v.fitted || (v.auto && v.contentKey !== key)) {
    fitView(v, b.w, b.h, w, h, margin, b.x0, b.y0);
    v.auto = true;
  } else if (v.sizeKey !== size) {
    const keep = v.scale / v.fitScale;
    v.fitScale = Math.min(w / b.w, h / b.h) * (1 - 2 * margin);
    v.scale = v.fitScale * keep;
  }
  v.contentKey = key;
  v.sizeKey = size;
  return v;
}

// As syncView, for a picture that grows while the truck drives: the view goes over to the new fit in EASE_MS instead of in
// one frame, and takes ROOM_M more than was asked on the side that grew, so that it seldom moves. ``v.room``: what it fits.
// ``of``: which picture it is: another one is fitted at once. ``held``: a finger is on it, and it does not move under that.
const EASE_MS = 300;
const ROOM_M = 2;
const LOOSE = 1.6; // fitted to so much more than there is, with its room: fitted again
export function easeView(v, b, w, h, now, { of = null, held = false, margin = 0.04 } = {}) {
  const key = `${w}x${h}`;
  const fit = (r) => fitView({}, r.w, r.h, w, h, margin, r.x0, r.y0);
  if (v.auto && v.of !== of && !held) v.fitted = false;
  if (!held) v.of = of;
  if (!v.fitted) Object.assign(v, fitView(v, b.w, b.h, w, h, margin, b.x0, b.y0), { auto: true, room: b, ease: null, sizeKey: key });
  if (!v.auto) { // the operator's own view: only a canvas of another size counts
    v.ease = null;
    return syncView(v, b, w, h, margin);
  }
  if (v.sizeKey !== key) Object.assign(v, fit(v.room), { ease: null, sizeKey: key });
  if (held) { // gone on with from here once it is let go
    if (v.ease) Object.assign(v.ease, { at: now, from: [v.scale, v.cx, v.cy] });
    return v;
  }
  const r = v.room;
  const [x1, y1, X1, Y1] = [r.x0 + r.w, r.y0 + r.h, b.x0 + b.w, b.y0 + b.h];
  const past = [b.x0 < r.x0, b.y0 < r.y0, X1 > x1, Y1 > y1];
  const wide = { x0: b.x0 - ROOM_M, y0: b.y0 - ROOM_M, w: b.w + 2 * ROOM_M, h: b.h + 2 * ROOM_M };
  const loose = fit(wide).scale > LOOSE * fit(r).scale;
  if (loose || past.some(Boolean)) {
    const lo = [Math.min(r.x0, b.x0 - past[0] * ROOM_M), Math.min(r.y0, b.y0 - past[1] * ROOM_M)];
    const hi = [Math.max(x1, X1 + past[2] * ROOM_M), Math.max(y1, Y1 + past[3] * ROOM_M)];
    v.room = loose ? wide : { x0: lo[0], y0: lo[1], w: hi[0] - lo[0], h: hi[1] - lo[1] };
    v.ease = { at: now, from: [v.scale, v.cx, v.cy], to: fit(v.room) };
  }
  if (v.ease) {
    const { at, from, to } = v.ease;
    const t = Math.min(1, Math.max(0, (now - at) / EASE_MS));
    const k = t * t * (3 - 2 * t);
    [v.scale, v.cx, v.cy] = [to.scale, to.cx, to.cy].map((q, i) => from[i] + (q - from[i]) * k);
    v.fitScale = to.fitScale;
    if (t === 1) v.ease = null;
  }
  return v;
}

// (x0, y0) is the world's lower-left corner, e.g. a ROS map origin.
export function fitView(v, worldW, worldH, w, h, margin = 0.04, x0 = 0, y0 = 0) {
  v.fitScale = Math.min(w / worldW, h / worldH) * (1 - 2 * margin);
  v.scale = v.fitScale;
  v.cx = x0 + worldW / 2;
  v.cy = y0 + worldH / 2;
  v.fitted = true;
  return v;
}

export function worldToScreen(v, w, h, x, y) {
  return [w / 2 + (x - v.cx) * v.scale, h / 2 - (y - v.cy) * v.scale];
}

export function screenToWorld(v, w, h, px, py) {
  return [v.cx + (px - w / 2) / v.scale, v.cy - (py - h / 2) / v.scale];
}

// Zoom by `factor` keeping the world point under (px, py) where it is.
export function zoomAt(v, w, h, px, py, factor) {
  const [wx, wy] = screenToWorld(v, w, h, px, py);
  const lo = v.fitScale * MIN_ZOOM;
  const hi = v.fitScale * MAX_ZOOM;
  v.scale = Math.min(hi, Math.max(lo, v.scale * factor));
  v.cx = wx - (px - w / 2) / v.scale;
  v.cy = wy + (py - h / 2) / v.scale;
  v.auto = false;
  return v;
}

export function panBy(v, dx, dy) {
  v.cx -= dx / v.scale;
  v.cy += dy / v.scale;
  v.follow = false;
  v.auto = false;
  return v;
}

export function zoomPercent(v) {
  return v.fitted ? (v.scale / v.fitScale) * 100 : null;
}
