// The new page's map: the made map when the vehicle has one on, else what the scans showed so far (scanmap.js), the newest
// scan, and the truck to scale. Display only.

import { siteGridLike } from "./sitemap.js";
import { MIDDLE_M, placeNumbers, TRUCK } from "./goto.js";
import { goalOf } from "./spot.js";
import { BOX, ahead, nameUp, tailM } from "./moves.js";
import { EDGES, edgeAt, outOf, turnAt } from "./platforms.js";
import { contentBounds, easeView, worldToScreen } from "./mapview.js";

const canvas = (w, h) => Object.assign(document.createElement("canvas"), { width: w, height: h });
const rgb = (hex) => [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));

// the vehicle's picture is made for a dark page: walls, floor and unseen cells painted again in this page's colours
const painted = new WeakMap();
function repaint(bitmap, tok) {
  const was = painted.get(bitmap);
  if (was?.floor === tok.floor) return was.out;
  const out = canvas(bitmap.width, bitmap.height);
  const c = out.getContext("2d", { willReadFrequently: true });
  c.drawImage(bitmap, 0, 0);
  const im = c.getImageData(0, 0, out.width, out.height);
  const d = im.data;
  const by = { wall: [...rgb(tok.wall), 255], erased: [...rgb(tok.unseen), 255], floor: [...rgb(tok.floor), 255], unseen: [0, 0, 0, 0] };
  for (let i = 0; i < d.length; i += 4) d.set(by[classify(d[i + 3])], i);
  c.putImageData(im, 0, 0);
  painted.set(bitmap, { out, floor: tok.floor });
  return out;
}

// a pixel of tools/teleop_site_map.py encode_png by its alpha: a wall 235, a place the build erased something from 170
// (every other cell of it), the floor 70, not seen 0
export function classify(alpha) {
  return alpha > 200 ? "wall" : alpha > 120 ? "erased" : alpha > 30 ? "floor" : "unseen";
}

export function drawPageMap(cv, m, tok, view) {
  const box = cv.getBoundingClientRect();
  if (box.width < 2 || box.height < 2) return;
  const dpr = globalThis.devicePixelRatio || 1;
  const [W, H] = [Math.round(box.width * dpr), Math.round(box.height * dpr)];
  if (cv.width !== W || cv.height !== H) [cv.width, cv.height] = [W, H];
  const [w, h] = [box.width, box.height];
  const c = cv.getContext("2d");
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.fillStyle = tok.unseen;
  c.fillRect(0, 0, w, h);
  const frame = m.site ? siteGridLike(m.site.decl) : m.seen && !m.seen.empty ? m.seen : null;
  if (!frame && !m.pose) return;
  easeView(view, contentBounds(frame, null, m.pose ? { pose: m.pose } : null), w, h, performance.now(),
    { of: m.site ? m.site.decl.url ?? m.site.decl.map_id : "seen", held: m.held });
  const P = (x, y) => worldToScreen(view, w, h, x, y);
  const s = view.scale;
  c.imageSmoothingEnabled = false;
  if (m.site) {
    const { origin_m: o, width, height, resolution_m: r } = frame.head;
    c.drawImage(repaint(m.site.bitmap, tok), ...P(o[0], o[1] + height * r), width * r * s, height * r * s);
  } else if (frame) {
    const im = m.seen.image(canvas, rgb(tok.floor), rgb(tok.wall), performance.now() / 1000);
    c.drawImage(im.canvas, ...P(im.x, im.y), im.m * s, im.m * s);
  }
  if (m.scan) {
    c.fillStyle = tok.wall;
    const q = Math.max(3, 0.04 * s);
    for (let i = 0; i < m.scan.length; i += 2) {
      const [x, y] = P(m.scan[i], m.scan[i + 1]);
      c.fillRect(x - q / 2, y - q / 2, q, q);
    }
  }
  if (m.platforms) drawPlatforms(c, P, s, m.platforms, [m.move?.pallet, m.move?.drop].filter(Boolean), tok);
  for (const u of m.unseen ?? []) drawUnseen(c, P(...u.at), Math.max(15, (u.size_m / 2) * s), tok);
  for (const [a, b, text] of m.rules ?? []) drawGap(c, P(...a), P(...b), text, tok);
  if (m.stood) drawStood(c, P(...m.stood), tok);
  if (m.move) drawMarks(c, P, s, m.move, tok, m.pose && ((at) => awayM(m.pose, m.chassis, at)));
  if (m.pose) {
    const p = [m.pose.x_m, m.pose.y_m, (m.pose.yaw_rad * 180) / Math.PI];
    if (m.move?.load) drawBox(c, P, [...ahead(p, 0.96), p[2]], tok); // on its forks
    drawTruck(c, P, s, m.pose, m.chassis, tok);
  }
  if (m.move?.maybe) { // nobody knows yet: for the person to say
    c.globalAlpha = 0.45;
    drawTruck(c, P, s, { x_m: m.move.maybe[0], y_m: m.move.maybe[1], yaw_rad: m.move.maybe[2] }, m.chassis, tok);
    c.globalAlpha = 1;
  }
  const places = m.move?.places ?? [];
  for (const [x, y, yaw] of places) drawTruck(c, P, s, { x_m: x, y_m: y, yaw_rad: yaw }, m.chassis, tok);
  if (places.length > 1) placeNumbers(places).forEach((at, i) => tag(c, P(...at), `${i + 1}`, tok.ink, tok)); // where a press is told apart by (candidateHit)
  drawRule(c, w, h, s, tok);
}

const bodyOf = (chassis) => ({ front: chassis?.nose_from_rear_m ?? 1.29, rear: chassis?.rear_overhang_m ?? 0.17, half: chassis?.half_width_m ?? 0.315 });
// from the truck's outline, its forks counted in, to a place on the map: what a person measures on the floor
export function awayM(pose, chassis, [x, y]) {
  const { front, rear, half } = bodyOf(chassis);
  const [dx, dy, cs, sn] = [x - pose.x_m, y - pose.y_m, Math.cos(pose.yaw_rad), Math.sin(pose.yaw_rad)];
  const [along, side] = [dx * cs + dy * sn, dy * cs - dx * sn];
  return Math.hypot(Math.max(0, along - front, -rear - along), Math.max(0, Math.abs(side) - half));
}
// the map's measure: 1 m, but where that is too short to see or too long for the map
export function ruleM(scale, width) {
  const fits = (m) => m * scale >= 40 && m * scale <= width * 0.4;
  return [1, 2, 5, 10, 20, 50, 0.5, 0.2, 0.1, 0.05].find(fits) ?? 1;
}
function drawRule(c, w, h, s, tok) { // over the size buttons
  const m = ruleM(s, w);
  const [x1, y] = [w - 16, h - 74];
  const x0 = x1 - m * s;
  c.lineCap = c.lineJoin = "round";
  for (const [color, wide] of [[tok.panel, 8], [tok.ink, 3]]) {
    Object.assign(c, { strokeStyle: color, lineWidth: wide });
    c.beginPath();
    for (const [x, up] of [[x0, 8], [x0, 0], [x1, 0], [x1, 8]]) c.lineTo(x, y - up);
    c.stroke();
  }
  Object.assign(c, { font: `600 15px ${FACE}`, textAlign: "center", textBaseline: "alphabetic", strokeStyle: tok.panel, lineWidth: 5, fillStyle: tok.ink });
  for (const how of ["strokeText", "fillText"]) c[how](`${m} m`, (x0 + x1) / 2, y - 8);
}

// ------------------------------------------------------------------ the places of a pallet move
const FACE = '"IBM Plex Sans KR", "Pretendard", "Noto Sans KR", "Noto Sans CJK KR", sans-serif';
const shape = (c, P, [x, y, deg], pts, close = true) => {
  const [cs, sn] = [Math.cos((deg * Math.PI) / 180), Math.sin((deg * Math.PI) / 180)];
  c.beginPath();
  for (const [a, b] of pts) c.lineTo(...P(x + a * cs - b * sn, y + a * sn + b * cs));
  if (close) c.closePath();
};
function tag(c, [x, y], text, color, tok, hollow = false) {
  c.font = `600 15px ${FACE}`;
  const w = c.measureText(text).width + 16;
  const wide = c.canvas?.clientWidth ?? 0;
  if (x > 0 && x < wide) [x, y] = [Math.max(w / 2 + 2, Math.min(wide - w / 2 - 2, x)), y > -30 ? Math.max(15, y) : y]; // whole at the map's edge
  c.beginPath();
  c.roundRect(x - w / 2, y - 13, w, 26, 4);
  c.fillStyle = hollow ? tok.panel : color;
  c.fill();
  if (hollow) Object.assign(c, { strokeStyle: color, lineWidth: 2 }), c.stroke();
  Object.assign(c, { fillStyle: hollow ? color : tok["on-ink"], textAlign: "center", textBaseline: "middle" });
  c.fillText(text, x, y + 1);
}
function drawBox(c, P, f, tok) { // its boards across the forks
  const { deep, half } = BOX;
  shape(c, P, f, [[0, half], [deep, half], [deep, -half], [0, -half]]);
  c.fillStyle = tok.pallet;
  c.fill();
  Object.assign(c, { strokeStyle: tok["on-ink"], lineWidth: 1.5 });
  for (const a of [0.33, 0.66]) {
    shape(c, P, f, [[deep * a, half], [deep * a, -half]], false);
    c.stroke();
  }
}
function arrow(c, P, s, f, color, tok, held) { // the way the forks go in; its tail turns the mark
  Object.assign(c, { strokeStyle: color, lineWidth: 4 });
  shape(c, P, f, [[-tailM(s), 0], [-0.08, 0]], false);
  c.stroke();
  shape(c, P, f, [[-0.24, 0.12], [-0.08, 0], [-0.24, -0.12]], false);
  c.stroke();
  if (!held) return;
  c.beginPath();
  c.arc(...P(...ahead(f, -tailM(s))), 9, 0, 7);
  c.fillStyle = tok.panel;
  c.fill();
  c.stroke();
}
const markNameY = (y, s) => y - nameUp(s);
function drawMarks(c, P, s, m, tok, away = null) {
  c.lineJoin = c.lineCap = "round";
  const far = (k, f) => (away && m.edit.includes(k) ? `, 차에서 ${away(f).toFixed(1)} m` : ""); // while it is being marked
  const beside = (f) => { const [x, y] = P(...ahead(f, 0.15)); return [x, markNameY(y, s)]; };
  if (m.path?.length > 1) {
    c.beginPath();
    for (const [x, y] of m.path) c.lineTo(...P(x, y));
    Object.assign(c, { strokeStyle: tok.ink, lineWidth: 3 });
    c.stroke();
  }
  if (m.home) {
    shape(c, P, m.home, [[1.29, 0.33], [1.29, -0.33], [-0.17, -0.33], [-0.17, 0.33]]);
    Object.assign(c, { strokeStyle: tok["go-deep"], lineWidth: 3 });
    c.setLineDash([9, 6]);
    c.stroke();
    c.setLineDash([]);
  }
  for (const f of m.offers?.places ?? []) { // one press takes it as it is
    const pallet = m.offers.what === "pallet";
    if (pallet) drawBox(c, P, f, tok);
    const [d, h] = [BOX.deep + 0.05, BOX.half + 0.05];
    shape(c, P, f, [[-0.05, h], [d, h], [d, -h], [-0.05, -h]]);
    Object.assign(c, { strokeStyle: pallet ? tok.pallet : tok.drop, lineWidth: 3 });
    c.setLineDash([4, 5]);
    c.stroke();
    c.setLineDash([]);
    tag(c, beside(f), m.offers.label ?? (pallet ? "옮긴 팔레트" : "지난번 자리"), pallet ? tok.pallet : tok.drop, tok, true);
  }
  if (m.shut) { // what is to be taken away before the pallet
    const [x, y] = P(...m.shut);
    c.beginPath();
    c.arc(x, y, Math.max(12, 0.25 * s), 0, 7);
    Object.assign(c, { strokeStyle: tok.alarm, lineWidth: 4 });
    c.stroke();
    tag(c, [x, y - Math.max(12, 0.25 * s) - 16], "치울 것", tok.alarm, tok, true);
  }
  if (m.spot || m.target) drawSpot(c, P, s, m, tok, away);
  if (m.pallet && m.drop && m.edit.length) {
    c.beginPath();
    c.moveTo(...P(...m.pallet));
    c.lineTo(...P(...m.drop));
    Object.assign(c, { strokeStyle: tok.soft, lineWidth: 2 });
    c.setLineDash([2, 8]);
    c.stroke();
    c.setLineDash([]);
  }
  if (m.drop && !m.down) {
    arrow(c, P, s, m.drop, tok.drop, tok, m.edit.includes("drop"));
    const [d, h] = [BOX.deep + 0.05, BOX.half + 0.05];
    shape(c, P, m.drop, [[0, h], [d, h], [d, -h], [0, -h]]);
    Object.assign(c, { fillStyle: tok.panel, strokeStyle: tok.drop, lineWidth: 3 });
    c.fill();
    c.setLineDash([7, 5]);
    c.stroke();
    c.setLineDash([]);
    tag(c, beside(m.drop), `내릴 곳${far("drop", m.drop)}`, tok.drop, tok, true);
  }
  if (m.pallet && !m.load) {
    const f = m.down ? m.drop : m.pallet;
    if (!m.down) arrow(c, P, s, f, tok.pallet, tok, m.edit.includes("pallet"));
    drawBox(c, P, f, tok);
    tag(c, beside(f), m.down ? "옮긴 팔레트" : `팔레트${far("pallet", f)}`, tok.pallet, tok);
  }
}

// where the truck is sent: a ring as pressed, the outline it is to stand in once the way to look or the free spot is known
function drawSpot(c, P, s, { spot, target }, tok, away) {
  const yaw = target?.[2] ?? spot?.yaw ?? null;
  const rear = target ?? (spot && yaw !== null ? [...goalOf(spot).goal, yaw] : null);
  const at = rear ? [rear[0] + MIDDLE_M * Math.cos(yaw), rear[1] + MIDDLE_M * Math.sin(yaw)] : spot.at;
  if (rear) {
    const f = [rear[0], rear[1], (yaw * 180) / Math.PI];
    shape(c, P, f, [[TRUCK.front, 0.33], [TRUCK.front, -0.33], [-TRUCK.rear, -0.33], [-TRUCK.rear, 0.33]]);
    Object.assign(c, { strokeStyle: tok.drop, lineWidth: 3 });
    c.setLineDash([9, 6]);
    c.stroke();
    c.setLineDash([]);
    shape(c, P, f, [[0.5, 0.16], [0.8, 0], [0.5, -0.16]], false); // which way it looks there
    c.stroke();
  } else {
    c.beginPath();
    c.arc(...P(...at), 13, 0, 7);
    Object.assign(c, { strokeStyle: tok.drop, lineWidth: 4 });
    c.stroke();
    c.beginPath();
    c.arc(...P(...at), 4, 0, 7);
    c.fillStyle = tok.drop;
    c.fill();
  }
  const [x, y] = P(...at);
  tag(c, [x, y - 32 - (rear ? 0.45 * s : 0)], `갈 곳${away && spot ? `, 차에서 ${away(at).toFixed(1)} m` : ""}`, tok.drop, tok, true);
}

// low boxes the truck goes round: hatched as something that stands there; the one being changed has its edges and its turn to hold
// the middles of a made map's wall cells, on the map
const cells = new WeakMap();
export function wallCells(site) {
  if (!site) return [];
  if (!cells.has(site.bitmap)) {
    const { origin_m: o, width, height, resolution_m: r } = siteGridLike(site.decl).head;
    const c = canvas(width, height).getContext("2d", { willReadFrequently: true });
    c.drawImage(site.bitmap, 0, 0);
    const d = c.getImageData(0, 0, width, height).data;
    const out = [];
    for (let i = 3; i < d.length; i += 4) if (classify(d[i]) === "wall") { const k = (i - 3) / 4; out.push([o[0] + (k % width + 0.5) * r, o[1] + (height - Math.floor(k / width) - 0.5) * r]); }
    cells.set(site.bitmap, out);
  }
  return cells.get(site.bitmap);
}
// where a made map shows floor the truck may drive on: what is a wall, was erased, was never seen, is off the map or outside
// ``zone`` ([x0, x1, y0, y1], or null) is closed to its planner too. Of an erased place every other cell is drawn as one: floor
// beside such a cell is taken for erased as well
const grounds = new WeakMap();
export function groundOf(site, zone = null) {
  if (!site) return null;
  const { origin_m: o, width, height, resolution_m: r } = siteGridLike(site.decl).head;
  if (!grounds.has(site.bitmap)) {
    const c = canvas(width, height).getContext("2d", { willReadFrequently: true });
    c.drawImage(site.bitmap, 0, 0);
    grounds.set(site.bitmap, floorCells(c.getImageData(0, 0, width, height).data, width, height));
  }
  const floor = grounds.get(site.bitmap);
  return { step: r, free: (x, y) => {
    const [i, j] = [Math.floor((x - o[0]) / r), height - 1 - Math.floor((y - o[1]) / r)];
    return i >= 0 && i < width && j >= 0 && j < height && floor[j * width + i] === 1 && !(zone && (x < zone[0] || x > zone[1] || y < zone[2] || y > zone[3]));
  } };
}
export function floorCells(rgba, width, height) {
  const is = (i, j, what) => i >= 0 && i < width && j >= 0 && j < height && classify(rgba[4 * (j * width + i) + 3]) === what;
  const out = new Uint8Array(width * height);
  for (let j = 0; j < height; j++) for (let i = 0; i < width; i++) {
    out[j * width + i] = is(i, j, "floor") && ![[1, 0], [-1, 0], [0, 1], [0, -1]].some(([a, b]) => is(i + a, j + b, "erased")) ? 1 : 0;
  }
  return out;
}
function drawGap(c, a, b, text, tok) { // from a marked place to the wall measured there
  c.lineCap = "round";
  for (const [color, wide] of [[tok.panel, 6], [tok.ink, 2.5]]) {
    Object.assign(c, { strokeStyle: color, lineWidth: wide });
    c.beginPath();
    c.moveTo(...a);
    c.lineTo(...b);
    c.stroke();
  }
  tag(c, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], text, tok.ink, tok, true);
}
function drawStood(c, [x, y], tok) { // where the truck stopped short of home; which way it faces is not told
  c.beginPath();
  c.arc(x, y, 9, 0, 7);
  Object.assign(c, { fillStyle: tok.go, strokeStyle: tok.dark, lineWidth: 2.5 });
  c.fill();
  c.stroke();
  tag(c, [x, y - 28], "차가 멈춘 곳", tok.ink, tok);
}
function drawUnseen(c, [x, y], r, tok) { // a place the look round left out
  c.beginPath();
  c.arc(x, y, r, 0, 7);
  Object.assign(c, { strokeStyle: tok.ink, lineWidth: 2.5 });
  c.setLineDash([7, 5]);
  c.stroke();
  c.setLineDash([]);
  Object.assign(c, { font: `700 18px ${FACE}`, fillStyle: tok.ink, textAlign: "center", textBaseline: "middle" });
  c.fillText("?", x, y + 1);
}
// the first of ``at`` (screen places of a label) with no marked place under it, its name and arrow counted in; else the first
export function clearOf(at, marks, P, s) {
  const taken = marks.flatMap((f) => {
    const [x, y] = P(...ahead(f, 0.15));
    return [[x, y], [x, markNameY(y, s)], P(...ahead(f, -tailM(s) / 2)), P(...ahead(f, -tailM(s)))];
  });
  return at.find(([x, y]) => taken.every(([u, v]) => Math.abs(u - x) > 78 || Math.abs(v - y) > 28)) ?? at[0];
}
function drawPlatforms(c, P, s, { list, picked, over = null }, marks, tok) {
  c.lineJoin = c.lineCap = "round";
  for (const p of list) {
    const [a, b] = [p.deep / 2, p.wide / 2];
    const f = [p.x, p.y, p.deg];
    const box = [[a, b], [a, -b], [-a, -b], [-a, b]];
    c.save();
    shape(c, P, f, box);
    c.fillStyle = tok.panel;
    c.fill();
    c.clip();
    Object.assign(c, { strokeStyle: tok.edge, lineWidth: 2 });
    const [x0, y0] = P(p.x, p.y);
    const r = (Math.hypot(a, b) + 0.1) * s;
    const step = Math.max(11, r / 200); // so many lines at most
    for (let i = 0, d = -r; i < 420 && d <= r; i += 1, d += step) {
      c.beginPath();
      c.moveTo(x0 + d - r, y0 + r);
      c.lineTo(x0 + d + r, y0 - r);
      c.stroke();
    }
    c.restore();
    shape(c, P, f, box);
    Object.assign(c, { strokeStyle: p.id === picked ? tok.ink : tok.wall, lineWidth: p.id === picked ? 3.5 : 2.5 });
    if (p.unseen?.length) { // guessed, not seen: dashed
      const side = { back: [[a, b], [a, -b]], right: [[a, -b], [-a, -b]], front: [[-a, -b], [-a, b]], left: [[-a, b], [a, b]] };
      for (const [e, ends] of Object.entries(side)) {
        c.setLineDash(p.unseen.includes(e) ? [6, 7] : []);
        c.beginPath();
        c.moveTo(...P(...outOf(p, ends[0])));
        c.lineTo(...P(...outOf(p, ends[1])));
        c.stroke();
      }
      c.setLineDash([]);
    } else c.stroke();
    if (p.id === picked) {
      const hold = (q, r2) => {
        c.beginPath();
        c.arc(...q, r2, 0, 7);
        Object.assign(c, { fillStyle: tok.panel, strokeStyle: tok.ink, lineWidth: 3 });
        c.fill();
        c.stroke();
      };
      const [cx, cy] = P(...outOf(p, [a, b]));
      const [tx, ty] = P(...turnAt(p, s));
      c.beginPath();
      c.moveTo(cx, cy);
      c.lineTo(tx, ty);
      c.stroke();
      hold([tx, ty], 11);
      c.beginPath(); // the turn's own sign
      c.arc(tx, ty, 5, 0.6, 5.4);
      c.lineWidth = 2;
      c.stroke();
      for (const e of Object.keys(EDGES)) hold(P(...edgeAt(p, e)), 7);
    }
    const ends = box.map((q) => P(...outOf(p, q)));
    const [xs, ys] = [0, 1].map((i) => ends.map((q) => q[i]));
    const high = `높이 ${Math.round(p.high * 100)} cm`, all = `${high} · 점선 쪽은 더 길 수 있음`;
    c.font = `600 15px ${FACE}`; // tag's
    const [across, room] = [c.measureText(all).width, Math.max(...xs) - Math.min(...xs)];
    const word = p.unseen?.length && across < 3 * room ? all : high; // drawn small, the dashes say it (and its card)
    const wide = c.measureText(word).width, over_it = wide < 1.2 * room ? [[x0, y0]] : []; // else beside it: it would hide the platform
    const place = clearOf([...over_it, [x0, Math.max(...ys) + 20], [Math.max(...xs) + wide / 2 + 14, y0], [Math.min(...xs) - wide / 2 - 14, y0], [x0, Math.min(...ys) - 20]], marks, P, s);
    tag(c, place, word, over !== null && p.high > over + 1e-9 ? tok.alarm : tok.ink, tok, true);
  }
}

function drawTruck(c, P, s, p, chassis, tok) {
  const { front, rear, half } = bodyOf(chassis);
  const body = front * 0.72;
  const [cs, sn] = [Math.cos(p.yaw_rad), Math.sin(p.yaw_rad)];
  const path = (pts, close = true) => {
    c.beginPath();
    for (const [a, b] of pts) c.lineTo(...P(p.x_m + a * cs - b * sn, p.y_m + a * sn + b * cs));
    if (close) c.closePath();
  };
  c.lineJoin = c.lineCap = "round";
  c.fillStyle = tok.ink;
  c.strokeStyle = tok.dark;
  for (const k of [1, -1]) {
    path([[body, k * half * 0.63], [front, k * half * 0.63], [front, k * half * 0.29], [body, k * half * 0.29]]);
    c.fill();
  }
  path([[body, half - 0.05], [body, 0.05 - half], [body - 0.08, -half], [-rear, -half], [-rear, half], [body - 0.08, half]]);
  c.fillStyle = tok.go;
  c.lineWidth = 2.5;
  c.fill();
  c.stroke();
  path([[body - 0.1, half * 0.76], [body - 0.1, -half * 0.76]], false);
  c.lineWidth = Math.max(4, 0.07 * s);
  c.stroke();
  path([[0.28, 0.12], [0.52, 0], [0.28, -0.12]], false); // which way it looks
  c.lineWidth = 3;
  c.stroke();
}
