// Teleop console (d): the depth picture's window. Pure helpers (no DOM, no clocks): the legend from the welcome's
// declaration, whether a decoded frame may replace the one shown, and the empty state. The window has its own media
// connection, opened only while the window is open, so a slow depth frame never shares a socket with the colour
// picture (Codex plan review P2); it never draws over or hides the colour camera (the video mode reads that one).

export const DEPTH_STALE_S = 1.0; // the depth row's limit in the status table (the vehicle drops it after 1 s)

export function depthLegend(decl) {
  const range = decl?.range_m;
  const colours = decl?.colours;
  if (!Array.isArray(range) || range.length !== 2 || !Array.isArray(colours) || colours.length < 2) return null;
  const n = colours.length - 1;
  const stops = colours.map((c, i) => `rgb(${c[0]}, ${c[1]}, ${c[2]}) ${Math.round((i / n) * 100)}%`);
  return { gradient: `linear-gradient(to right, ${stops.join(", ")})`, near: `${range[0]} m`, far: `${range[1]} m` };
}

export function emptyDepth() {
  return { bitmap: null, frameId: null, lastAt: null, receivedAt: null, aged: false, epoch: null };
}

// A decoded frame replaces the shown one only if it is still this session's and newer than what is shown
// (Codex plan review P3: a decode that ends after a new welcome or out of order must not paint an old frame).
export function depthAccepts(shown, head, epoch) {
  if (head?.t !== "depth" || head.session_epoch !== epoch) return false;
  if (shown?.epoch !== epoch || shown.frameId === null) return true;
  return Number.isFinite(head.frame_id) && head.frame_id > shown.frameId;
}
