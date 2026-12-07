// The occupancy grid as one image, and a draw that cannot take the frame loop down with it (teleop console (a),
// docs/plans/2026-12-07-teleop-console-scan-grid.md).
//
// gridImage: one pixel per cell, rows flipped so the image's top row is the grid's last row of y (the map's y points
// up). Built once per grid object -- a new grid arrives at most once a second -- and then drawn with drawImage, so a
// frame no longer walks every cell. `make(w, h)` returns a canvas-like object (a page canvas, an OffscreenCanvas or
// a test double) with getContext("2d").
//
// safeCall: runs one draw; a throw comes back as { ok: false, error } instead of escaping the frame, so the caller
// turns off only that display and the teleop sending in the same frame goes on.

const cache = new WeakMap();

export function gridImage(grid, colors, make) {
  const key = `${colors.free}|${colors.occupied}`;
  const hit = cache.get(grid);
  if (hit && hit.key === key) return hit.image;
  const { width: nx, height: ny } = grid.head;
  const values = grid.head.values ?? { unknown: 0, free: 1, occupied: 2 };
  const cells = grid.cells;
  const image = make(nx, ny);
  const c = image.getContext("2d");
  for (const [value, color] of [[values.free, colors.free], [values.occupied, colors.occupied]]) {
    c.fillStyle = color;
    for (let j = 0; j < ny; j += 1) {
      const row = ny - 1 - j;
      for (let i = 0; i < nx; i += 1) {
        if (cells[j * nx + i] === value) c.fillRect(i, row, 1, 1);
      }
    }
  }
  cache.set(grid, { key, image });
  return image;
}

export function safeCall(fn) {
  try {
    fn();
    return { ok: true, error: null };
  } catch (error) {
    return { ok: false, error: String(error?.message ?? error) };
  }
}
