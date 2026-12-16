// Top-down map: occupancy grid, LiDAR points, plan as a road with nodes, pallets and
// destinations as stations, the truck with its mode glow and tag, and the teleop
// predicted sweep. Display only; nothing here decides motion.

import { contentBounds, syncView, worldToScreen } from "./mapview.js";
import { palletKindLabel } from "./profile.js";
import { poseCheckOf, poseZones } from "./posecheck.js";
import { gridImage } from "./gridimage.js";
import { siteGridLike, VIEW_SOURCE_TEXT } from "./sitemap.js";

function makeCanvas(w, h) {
  if (typeof OffscreenCanvas !== "undefined") return new OffscreenCanvas(w, h);
  const cv = document.createElement("canvas");
  cv.width = w;
  cv.height = h;
  return cv;
}

export function fitCanvas(cv) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const rc = cv.getBoundingClientRect();
  const w = Math.max(1, Math.round(rc.width * dpr));
  const h = Math.max(1, Math.round(rc.height * dpr));
  if (cv.width !== w || cv.height !== h) {
    cv.width = w;
    cv.height = h;
  }
  return { w, h, dpr };
}

// Predicted sweep of the body corners for the commanded curvature (rear-axle model).
export function predictSweep(pose, curvature, direction, chassis, steps = 30, ds = 0.08) {
  let { x_m: x, y_m: y, yaw_rad: yaw } = pose;
  const left = [];
  const right = [];
  const front = direction >= 0 ? chassis.nose_from_rear_m : -chassis.rear_overhang_m;
  const half = chassis.half_width_m;
  for (let i = 0; i <= steps; i += 1) {
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    left.push([x + c * front - s * half, y + s * front + c * half]);
    right.push([x + c * front + s * half, y + s * front - c * half]);
    x += direction * ds * c;
    y += direction * ds * s;
    yaw += direction * ds * curvature;
  }
  return { left, right };
}

// World rectangle covered by the grid: lower-left corner and size, metres.
export function worldBounds(grid) {
  if (!grid) return { x0: 0, y0: 0, w: 14, h: 9 };
  const [x0, y0] = grid.head.origin_m ?? [0, 0];
  return { x0, y0, w: grid.head.width * grid.head.resolution_m, h: grid.head.height * grid.head.resolution_m };
}

const REAR_AXLE_FROM_BASE_M = 0.34; // base_link is this far ahead of the rear axle (start_reloc.REAR_AXLE_OFFSET_M)
const MODE_TOK = { AUTO: "accent", TELEOP: "teleop", STOPPED: "crit" };

function roundRect(c, x, y, w, h, r) {
  c.beginPath();
  c.moveTo(x + r, y);
  c.arcTo(x + w, y, x + w, y + h, r);
  c.arcTo(x + w, y + h, x, y + h, r);
  c.arcTo(x, y + h, x, y, r);
  c.arcTo(x, y, x + w, y, r);
  c.closePath();
}

function tag(c, text, x, y, color, tok) {
  c.font = `600 11px ${tok.font}`;
  const tw = c.measureText(text).width;
  const w = tw + 24;
  roundRect(c, x - w / 2, y, w, 19, 6);
  c.fillStyle = "rgba(13,15,20,0.9)";
  c.fill();
  c.strokeStyle = color;
  c.lineWidth = 1;
  c.stroke();
  c.fillStyle = color;
  c.beginPath();
  c.arc(x - w / 2 + 9, y + 9.5, 3, 0, Math.PI * 2);
  c.fill();
  c.fillStyle = tok.fg;
  c.textAlign = "left";
  c.textBaseline = "middle";
  c.fillText(text, x - w / 2 + 16, y + 10);
  c.textBaseline = "alphabetic";
}

export function drawMap(cv, model, tok, view, layers) {
  const { w: W, h: H, dpr } = fitCanvas(cv);
  const w = W / dpr;
  const h = H / dpr;
  const c = cv.getContext("2d");
  const grid = model.grid;
  // teleop console (c): in the map view the survey map's rectangle stands where the local grid's would
  const site = model.siteMap;
  const frameGrid = grid ?? siteGridLike(site?.decl);
  const B = worldBounds(frameGrid); // the grid's own rectangle (its cells and lines)
  syncView(view, contentBounds(frameGrid, model.targets, model.state, model.caseAView), w, h);
  const st = model.state;
  if (view.follow && st?.pose) {
    view.cx = st.pose.x_m;
    view.cy = st.pose.y_m;
  }
  const P = (x, y) => worldToScreen(view, w, h, x, y);
  const sc = view.scale;
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.fillStyle = tok["map-bg"];
  c.fillRect(0, 0, w, h);

  // the survey map first, under everything (teleop console (c)): its own guard -- a throw here turns off only the site
  // map (model.onSiteMapError), the rest of the map is drawn as before
  if (site?.bitmap) {
    try {
      const d = site.decl;
      const [x, y] = P(d.origin_m[0], d.origin_m[1] + d.height * d.resolution_m);
      const smooth = c.imageSmoothingEnabled;
      c.imageSmoothingEnabled = false;
      c.drawImage(site.bitmap, x, y, d.width * d.resolution_m * sc, d.height * d.resolution_m * sc);
      c.imageSmoothingEnabled = smooth;
    } catch (error) {
      model.onSiteMapError?.(String(error?.message ?? error));
    }
  }

  // grid cells: free floor slightly lifted, occupied in blue, unknown left dark
  // (one image per grid, built when the grid arrives -- at most 1 Hz -- and scaled here: a frame no longer walks the
  // cells; nearest-neighbour so a cell stays a square)
  if (grid && layers.grid) {
    const img = gridImage(grid, { free: tok["map-free"], occupied: tok.obst }, makeCanvas);
    const [x, y] = P(B.x0, B.y0 + B.h);
    const smooth = c.imageSmoothingEnabled;
    c.imageSmoothingEnabled = false;
    c.drawImage(img, x, y, B.w * sc, B.h * sc);
    c.imageSmoothingEnabled = smooth;
  }
  // metre lines, brighter every 5 m
  // never more lines than a frame can draw: a huge or far rectangle skips them, the frame loop goes on (Codex impl
  // r1 P2-5 for the survey map; the loader also refuses such a map)
  const lineSteps = (B.w + B.h) <= 4000 && Number.isFinite(B.x0 + B.y0 + B.w + B.h)
    ? [[1, tok["map-grid"], 1], [5, tok["line-2"], 1]] : [];
  for (const [step, color, lw] of lineSteps) {
    c.strokeStyle = color;
    c.lineWidth = lw;
    c.beginPath();
    for (let x = Math.ceil(B.x0 / step) * step; x <= B.x0 + B.w + 1e-9; x += step) {
      const [a, b] = P(x, B.y0);
      const [, d] = P(x, B.y0 + B.h);
      c.moveTo(Math.round(a) + 0.5, b);
      c.lineTo(Math.round(a) + 0.5, d);
    }
    for (let y = Math.ceil(B.y0 / step) * step; y <= B.y0 + B.h + 1e-9; y += step) {
      const [a, b] = P(B.x0, y);
      const [cc] = P(B.x0 + B.w, y);
      c.moveTo(a, Math.round(b) + 0.5);
      c.lineTo(cc, Math.round(b) + 0.5);
    }
    c.stroke();
  }

  const targets = model.targets;
  const mission = st?.mission;
  const label = (text, x, y, color) => {
    c.font = `500 11px ${tok.font}`;
    c.fillStyle = color;
    c.textAlign = "center";
    c.fillText(text, x, y);
  };
  if (targets) {
    // destinations: dashed bays with an approach stub
    for (const d of targets.destinations) {
      const sel = mission && mission.destination_id === d.destination_id && ["running", "paused", "held", "resuming"].includes(mission.status);
      const [x, y] = P(d.pose.x_m, d.pose.y_m);
      const s = 0.9 * sc;
      c.save();
      c.translate(x, y);
      c.rotate(-d.pose.yaw_rad);
      c.fillStyle = tok["station-fill"];
      c.strokeStyle = sel ? tok.accent : tok.dest;
      c.lineWidth = sel ? 2 : 1.4;
      c.setLineDash([5, 4]);
      c.fillRect(-s / 2, -s / 2, s, s);
      c.strokeRect(-s / 2, -s / 2, s, s);
      c.setLineDash([]);
      c.restore();
      label(`하역 ${d.destination_id}`, x, y + s / 2 + 15, sel ? tok.accent : tok.dest);
    }
    // pallets: station boxes with slats and an insertion stub on the approach side
    for (const p of targets.pallets) {
      if (p.state === "carried" || !p.pose) continue;
      const sel = mission && mission.pallet_id === p.pallet_id && ["running", "paused", "held", "resuming"].includes(mission.status);
      const [x, y] = P(p.pose.x_m, p.pose.y_m);
      const sized = Number.isFinite(p.depth_m) && Number.isFinite(p.width_m);
      const dw = (sized ? p.depth_m : 0.6) * sc; // unknown size: a nominal box drawn dashed
      const ws = (sized ? p.width_m : 0.6) * sc;
      c.save();
      c.translate(x, y);
      c.rotate(-p.pose.yaw_rad);
      c.strokeStyle = tok.dest;
      c.lineWidth = 2;
      c.beginPath();
      c.moveTo(-dw / 2, 0);
      c.lineTo(-dw / 2 - 0.45 * sc, 0);
      c.stroke();
      c.fillStyle = tok.node;
      c.beginPath();
      c.arc(-dw / 2 - 0.45 * sc, 0, 3.5, 0, Math.PI * 2);
      c.fill();
      c.fillStyle = tok["station-fill"];
      c.strokeStyle = sel ? tok.accent : p.state === "delivered" ? tok.ok : tok.station;
      c.lineWidth = sel ? 2.2 : 1.4;
      if (sel) {
        c.shadowColor = tok.accent;
        c.shadowBlur = 12;
      }
      c.fillRect(-dw / 2, -ws / 2, dw, ws);
      c.shadowBlur = 0;
      if (!sized) c.setLineDash([4, 3]);
      c.strokeRect(-dw / 2, -ws / 2, dw, ws);
      c.setLineDash([]);
      c.strokeStyle = tok.muted;
      c.globalAlpha = 0.5;
      c.lineWidth = 1;
      c.beginPath();
      for (const f of [-0.3, 0, 0.3]) {
        c.moveTo(-dw / 2 + 3, f * ws);
        c.lineTo(dw / 2 - 3, f * ws);
      }
      c.stroke();
      c.globalAlpha = 1;
      c.restore();
      label(`${p.pallet_id} · ${palletKindLabel(p.kind)}`, x, y + Math.max(dw, ws) / 2 + 15, sel ? tok.accent : tok.station);
    }
  }

  // U3c (operating plan 2.6, Codex round 1 P1-2): the region the pallet confirmation binds (pallet + bands) -- what
  // the operator's eyes must clear, dashed in the warning colour
  const cr = model.confirmRegion;
  if (Array.isArray(cr) && cr.length === 5 && cr.every(Number.isFinite)) {
    const [x, y] = P(cr[0], cr[1]);
    c.save();
    c.translate(x, y);
    c.rotate(-cr[4]);
    c.strokeStyle = tok.warn ?? "#f5a524";
    c.lineWidth = 1.6;
    c.setLineDash([6, 4]);
    c.strokeRect((-cr[2] / 2) * sc, (-cr[3] / 2) * sc, cr[2] * sc, cr[3] * sc);
    c.setLineDash([]);
    c.restore();
  }

  // 10b-2 (Codex impl round 1 P1-2): what a B confirmation binds -- the range rectangle the forks keep out of
  // (solid, danger), the area every stop must stay inside (dashed), the stand point; a refused plan's preview with
  // the area it would widen to
  const rect5 = (r, colour, dash) => {
    if (!Array.isArray(r) || r.length !== 5 || !r.every(Number.isFinite)) return;
    const [x, y] = P(r[0], r[1]);
    c.save();
    c.translate(x, y);
    c.rotate(-r[4]);
    c.strokeStyle = colour;
    c.lineWidth = 1.6;
    c.setLineDash(dash);
    c.strokeRect((-r[2] / 2) * sc, (-r[3] / 2) * sc, r[2] * sc, r[3] * sc);
    c.setLineDash([]);
    c.restore();
  };
  const bc = model.bConfirm;
  if (bc && typeof bc.key === "string") {
    rect5(bc.hull, tok.danger ?? "#e5484d", []);
    rect5(bc.area, tok.accent ?? "#3e9bff", [4, 4]);
    if (Array.isArray(bc.stand) && bc.stand.length === 3) {
      const [sx, sy] = P(bc.stand[0], bc.stand[1]);
      c.fillStyle = tok.accent ?? "#3e9bff";
      c.beginPath();
      c.arc(sx, sy, 4, 0, 2 * Math.PI);
      c.fill();
    }
  }
  const bp = model.bPreview;
  if (bp && Array.isArray(bp.poses) && bp.poses.length > 1) {
    rect5(bp.area, tok.warn ?? "#f5a524", [2, 3]);
    c.strokeStyle = tok.warn ?? "#f5a524";
    c.lineWidth = 2;
    c.beginPath();
    bp.poses.forEach(([x, y], i) => { const [px, py] = P(x, y); if (i) c.lineTo(px, py); else c.moveTo(px, py); });
    c.stroke();
  }

  // refusal bundle 2 (plan 4): the operating A mission's adopted path -- the approved corridor as a dashed band, the
  // path in the warning colour when it breaches (the road colour otherwise), reverse pieces dashed amber, greyed after
  // a replan
  const av = model.caseAView;
  if (av && Array.isArray(av.poses) && av.poses.length > 1) {
    c.save();
    if (av.replanned_since) c.globalAlpha = 0.35;
    const cor = av.corridor;
    if (Array.isArray(cor) && cor.length === 2 && Number.isFinite(av.half_m)) {
      const [ax, ay] = P(cor[0][0], cor[0][1]);
      const [bx, by] = P(cor[1][0], cor[1][1]);
      c.strokeStyle = tok.accent ?? "#3e9bff";
      c.lineWidth = Math.max(2, 2 * av.half_m * sc);
      c.globalAlpha *= 0.25;
      c.lineCap = "butt";
      c.beginPath();
      c.moveTo(ax, ay);
      c.lineTo(bx, by);
      c.stroke();
      c.globalAlpha /= 0.25;
      c.lineWidth = 1;
      c.setLineDash([5, 4]);
      const n = Math.hypot(bx - ax, by - ay) || 1;
      const [ox, oy] = [(-(by - ay) / n) * av.half_m * sc, ((bx - ax) / n) * av.half_m * sc];
      c.beginPath();
      for (const s_ of [1, -1]) {
        c.moveTo(ax + s_ * ox, ay + s_ * oy);
        c.lineTo(bx + s_ * ox, by + s_ * oy);
      }
      c.stroke();
      c.setLineDash([]);
    }
    const pts = av.poses.map(([x, y, dir]) => [...P(x, y), dir]);
    c.strokeStyle = av.breach ? (tok.warn ?? "#f5a524") : (tok["road-in"] ?? "#888");
    c.lineWidth = 2.5;
    c.beginPath();
    pts.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y)));
    c.stroke();
    // reverse pieces over it, wider and in the danger colour so they stand apart from a warning-coloured path; each
    // run of reverse samples is one sub-path so the dash keeps its rhythm along it (Codex impl r2 P3-1)
    c.strokeStyle = tok.danger ?? "#e5484d";
    c.lineWidth = 4;
    c.setLineDash([6, 5]);
    c.beginPath();
    let open = false;
    for (let i = 1; i < pts.length; i += 1) {
      if (pts[i][2] >= 0) {
        open = false;
        continue;
      }
      if (!open) c.moveTo(pts[i - 1][0], pts[i - 1][1]);
      c.lineTo(pts[i][0], pts[i][1]);
      open = true;
    }
    c.stroke();
    c.setLineDash([]);
    // the label (plan 4): this is the path as adopted, not a live plan
    const [lx, ly] = pts[0];
    c.font = `500 10.5px ${tok.font}`;
    c.fillStyle = av.breach ? (tok.warn ?? "#f5a524") : tok.fg;
    c.textAlign = "left";
    c.textBaseline = "bottom";
    c.fillText(av.replanned_since ? "채택 때 경로 (재계획됨)" : "채택 때 경로", lx + 6, ly - 6);
    c.textBaseline = "alphabetic";
    c.restore();
  }

  // plan as a road: wide grey band, darker core, reverse stretches dashed amber, nodes at cusps
  const plan = st?.plan;
  if (layers.plan && plan && plan.poses.length > 1 && st.mode !== "TELEOP") {
    const pts = plan.poses.map(([x, y, dir]) => [...P(x, y), dir]);
    c.lineCap = "round";
    c.lineJoin = "round";
    c.strokeStyle = tok.road;
    c.lineWidth = Math.max(7, 0.22 * sc);
    c.beginPath();
    pts.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y)));
    c.stroke();
    c.strokeStyle = tok["road-in"];
    c.lineWidth = Math.max(3, 0.1 * sc);
    c.stroke();
    c.strokeStyle = tok.warn;
    c.lineWidth = 2;
    c.setLineDash([6, 5]);
    c.beginPath();
    for (let i = 1; i < pts.length; i += 1) {
      if (pts[i][2] >= 0) continue;
      c.moveTo(pts[i - 1][0], pts[i - 1][1]);
      c.lineTo(pts[i][0], pts[i][1]);
    }
    c.stroke();
    c.setLineDash([]);
    c.lineCap = "butt";
    const nodes = [pts[0], pts[pts.length - 1]];
    for (let i = 2; i < pts.length; i += 1) if (Math.sign(pts[i][2]) !== Math.sign(pts[i - 1][2])) nodes.push(pts[i - 1]);
    for (const [x, y] of nodes) {
      c.fillStyle = tok["road-in"];
      c.strokeStyle = tok.node;
      c.lineWidth = 2;
      c.beginPath();
      c.arc(x, y, 5, 0, Math.PI * 2);
      c.fill();
      c.stroke();
    }
  }

  if (layers.sweep && st?.pose && st.mode === "TELEOP" && model.chassis) {
    const cmd = st.command || { speed_mps: 0, curvature_inv_m: 0 };
    const dir = cmd.speed_mps < 0 ? -1 : 1;
    const sweep = predictSweep(st.pose, cmd.curvature_inv_m, dir, model.chassis);
    c.strokeStyle = tok.teleop;
    c.lineWidth = 2;
    c.setLineDash([4, 4]);
    for (const side of [sweep.left, sweep.right]) {
      c.beginPath();
      side.forEach(([x, y], i) => {
        const [px, py] = P(x, y);
        if (i) c.lineTo(px, py);
        else c.moveTo(px, py);
      });
      c.stroke();
    }
    c.setLineDash([]);
  }

  if (layers.lidar) {
    c.fillStyle = tok.lidar;
    c.globalAlpha = model.scanApprox ? 0.4 : 1; // placed with a later pose: may be off
    const pts = model.scanPoints || [];
    for (let i = 0; i < pts.length; i += 2) {
      const [x, y] = P(pts[i], pts[i + 1]);
      c.fillRect(x - 1.2, y - 1.2, 2.4, 2.4);
    }
    c.globalAlpha = 1;
  }

  // truck: glow in the mode colour, chevron for heading, forks ahead, tag below
  if (st?.pose && model.chassis) {
    const ch = model.chassis;
    const p = st.pose;
    const color = model.stale ? tok.muted : tok[MODE_TOK[st.mode] ?? "robot"];
    if (model.stale) c.globalAlpha = 0.45; // an old pose is not a stopped truck
    const [x, y] = P(p.x_m, p.y_m);
    const bodyFront = ch.nose_from_rear_m - 0.36;
    const hw = ch.half_width_m * sc;
    c.save();
    c.translate(x, y);
    c.rotate(-p.yaw_rad);
    c.fillStyle = tok.station;
    for (const fy of [-0.17, 0.17]) c.fillRect(bodyFront * sc, (fy - 0.0275) * sc, 0.36 * sc, Math.max(2, 0.055 * sc));
    if (st.load?.state === "loaded" && targets) {
      const lp = targets.pallets.find((q) => q.pallet_id === st.load.pallet_id);
      if (lp && Number.isFinite(lp.depth_m) && Number.isFinite(lp.width_m)) {
        const off = ch.nose_from_rear_m - 0.33; // back face of the load: fork tip minus insertion depth
        c.fillStyle = "rgba(245,165,36,0.18)";
        c.strokeStyle = tok.dest;
        c.lineWidth = 1.6;
        c.fillRect(off * sc, (-lp.width_m / 2) * sc, lp.depth_m * sc, lp.width_m * sc);
        c.strokeRect(off * sc, (-lp.width_m / 2) * sc, lp.depth_m * sc, lp.width_m * sc);
      }
    }
    roundRect(c, -ch.rear_overhang_m * sc, -hw, (ch.rear_overhang_m + bodyFront) * sc, 2 * hw, Math.min(10, 0.12 * sc));
    c.shadowColor = color;
    c.shadowBlur = 22;
    c.fillStyle = tok.panel;
    c.fill();
    c.shadowBlur = 0;
    c.strokeStyle = color;
    c.lineWidth = 2;
    c.stroke();
    const mid = ((bodyFront - ch.rear_overhang_m) / 2) * sc;
    const a = Math.min(hw * 0.7, 0.2 * sc);
    c.strokeStyle = tok.fg;
    c.lineWidth = Math.max(2, 0.05 * sc);
    c.lineCap = "round";
    c.lineJoin = "round";
    c.beginPath();
    c.moveTo(mid - a * 0.5, -a);
    c.lineTo(mid + a * 0.5, 0);
    c.lineTo(mid - a * 0.5, a);
    c.stroke();
    c.lineCap = "butt";
    c.restore();
    const reach = (ch.nose_from_rear_m + 0.1) * sc;
    // teleop console (c): which estimate the pose is (start-referenced odometry, SLAM, local) when the vehicle says
    const source = st.view?.source ? VIEW_SOURCE_TEXT[st.view.source] ?? st.view.source : null;
    tag(c, `${model.vehicleId ?? "차량"} · ${model.stale ? "위치 지연" : st.mode_text ?? st.mode ?? "관찰"}${source ? ` · ${source}` : ""}`,
      x, y + Math.max(reach * 0.55, hw) + 8, color, tok);
    c.globalAlpha = 1;
  }

  // the unconfirmed position check: the hypothesis zones -- where a pallet would be relative to the truck if a
  // look-alike place were the true one, drawn around the estimate (plan 2026-11-02-unconfirmed-runner 4); dashed,
  // with one legend tag, so they are not read as the map's pallets
  const zones = poseZones(poseCheckOf(st));
  if (zones.length) {
    c.save();
    c.strokeStyle = tok.warn ?? tok.accent;
    c.setLineDash([5, 4]);
    c.lineWidth = 1.4;
    for (const poly of zones) {
      c.beginPath();
      poly.forEach(([wx, wy], k) => {
        const [px, py] = P(wx, wy);
        if (k === 0) c.moveTo(px, py); else c.lineTo(px, py);
      });
      c.closePath();
      c.stroke();
    }
    c.restore(); // their legend is in the pose band, always in view (Codex 2c P3)
  }

  // B-P2c: the start's candidates while the truck's place is unknown -- numbered rings with a heading tick and the
  // match score; the one armed by a first click is drawn filled (a second click on it sends the pick)
  const reloc = st?.slam?.reloc;
  if (reloc && !st?.pose) {
    for (const cand of reloc.candidates ?? []) {
      const [x, y] = P(cand.base[0], cand.base[1]);
      const armed = model.armedCandidate === cand.index;
      const r = Math.max(9, 0.3 * sc);
      c.save();
      c.translate(x, y);
      c.rotate(-cand.base[2]);
      c.strokeStyle = tok.accent;
      c.fillStyle = armed ? tok.accent : "rgba(0,0,0,0)";
      c.globalAlpha = armed ? 0.35 : 1;
      c.beginPath();
      c.arc(0, 0, r, 0, Math.PI * 2);
      c.fill();
      c.globalAlpha = 1;
      c.lineWidth = armed ? 2.6 : 1.8;
      c.stroke();
      c.beginPath(); // the heading: base_link forward
      c.moveTo(r * 0.2, 0);
      c.lineTo(r * 1.6, 0);
      c.stroke();
      c.restore();
      tag(c, `후보 ${cand.index + 1} · ${Number(cand.score).toFixed(2)}`, x, y + r + 8, tok.accent, tok);
    }
  }

  // F1 (plan 2026-10-31-operator-placed-start 1.2): the pose the operator is placing (dashed) and the preview of its
  // local re-match (solid, with the scan's endpoints at that pose) -- base_link poses, the truck drawn from its rear axle
  const outline = (base, style) => {
    if (!model.chassis) return;
    const ch = model.chassis;
    const [x, y] = P(base[0], base[1]);
    c.save();
    c.translate(x, y);
    c.rotate(-base[2]);
    c.setLineDash(style.dash);
    c.strokeStyle = style.color;
    c.lineWidth = 2;
    const rear = -REAR_AXLE_FROM_BASE_M - ch.rear_overhang_m;
    c.strokeRect(rear * sc, -ch.half_width_m * sc, (ch.rear_overhang_m + ch.nose_from_rear_m) * sc, 2 * ch.half_width_m * sc);
    c.beginPath();
    c.moveTo(0, 0);
    c.lineTo(0.6 * sc, 0);
    c.stroke();
    c.restore();
  };
  if (reloc && !st?.pose && reloc.state === "place_preview" && reloc.preview) {
    c.fillStyle = tok.accent;
    for (const [px, py] of reloc.preview_points ?? []) {
      const [x, y] = P(px, py);
      c.fillRect(x - 1.5, y - 1.5, 3, 3);
    }
    outline(reloc.preview, { color: tok.accent, dash: [] });
    // the forward direction, large (the lead's screen aid against a placement turned around, 2026-10-31)
    const [x, y] = P(reloc.preview[0], reloc.preview[1]);
    const len = Math.max(48, 1.6 * sc);
    c.save();
    c.translate(x, y);
    c.rotate(-reloc.preview[2]);
    c.strokeStyle = tok.accent;
    c.fillStyle = tok.accent;
    c.lineWidth = 4;
    c.setLineDash([]);
    c.beginPath();
    c.moveTo(0, 0);
    c.lineTo(len - 14, 0);
    c.stroke();
    c.beginPath();
    c.moveTo(len, 0);
    c.lineTo(len - 18, -10);
    c.lineTo(len - 18, 10);
    c.closePath();
    c.fill();
    c.restore();
    c.font = "bold 14px system-ui, sans-serif";
    c.fillText("전진", x + (len + 8) * Math.cos(reloc.preview[2]) - 14, y - (len + 8) * Math.sin(reloc.preview[2]) + 5);
  }
  if (model.placeGhost) outline(model.placeGhost, { color: tok.fg, dash: [6, 4] });

  // scale bar, top-left
  const meters = sc > 120 ? 0.5 : sc > 40 ? 1 : sc > 12 ? 5 : 10;
  c.fillStyle = tok.fg;
  c.fillRect(14, 16, meters * sc, 2);
  c.fillRect(14, 12, 1.5, 8);
  c.fillRect(14 + meters * sc - 1.5, 12, 1.5, 8);
  c.font = `500 10.5px ${tok.font}`;
  c.textAlign = "left";
  c.fillText(`${meters} m`, 18 + meters * sc, 20);
}

// Pallet under a screen point, if any (for picking on the map).
export function palletAt(view, w, h, targets, px, py) {
  if (!targets || !view.fitted) return null;
  for (const p of targets.pallets) {
    if (!p.pose) continue;
    const [x, y] = worldToScreen(view, w, h, p.pose.x_m, p.pose.y_m);
    const dx = px - x;
    const dy = py - y;
    const c = Math.cos(p.pose.yaw_rad);
    const s = Math.sin(p.pose.yaw_rad);
    // screen y is flipped: rotate into the pallet frame
    const lx = (dx * c - dy * s) / view.scale;
    const ly = (-dx * s - dy * c) / view.scale;
    const d = Number.isFinite(p.depth_m) ? p.depth_m : 0.6;
    const wd = Number.isFinite(p.width_m) ? p.width_m : 0.6;
    if (Math.abs(lx) <= d / 2 + 0.1 && Math.abs(ly) <= wd / 2 + 0.1) return p;
  }
  return null;
}
