// The new page's map: the made map when the vehicle has one on, else what the scans showed so far (scanmap.js), the newest
// scan, and the truck to scale. Display only.

import { siteGridLike } from "./sitemap.js";
import { contentBounds, syncView, worldToScreen } from "./mapview.js";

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
  syncView(view, contentBounds(frame, null, m.pose ? { pose: m.pose } : null), w, h);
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
  if (m.pose) drawTruck(c, P, s, m.pose, m.chassis, tok);
}

function drawTruck(c, P, s, p, chassis, tok) {
  const front = chassis?.nose_from_rear_m ?? 1.29;
  const rear = chassis?.rear_overhang_m ?? 0.17;
  const half = chassis?.half_width_m ?? 0.315;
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
