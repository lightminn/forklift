// The placed pallet and drop over the survey map (docs/plans/2026-12-17-map-placement.md 3): true size, the side the
// forklift enters with its arrows, the turn handle, the judged path, the camera's stand and what the camera found. Drawn
// after drawMap on the same canvas and view. Display only.
import { worldToScreen } from "./mapview.js";
import { cameraRegistration, candidateCentre, handlePoint, moveText, placementOf, putDown, putMark, shownItems, sizeOf, standMark, standsOf, supportUnder } from "./placement.js";
import { recognitionOf } from "./realrecognition.js";

const COLOR = { pallet: "#f5a524", drop: "#60a5fa", found: "#34d399", stand: "#3b82f6", bad: "#ef4444", put: "#9aa4b2" };

export function drawPlacement(cv, { status, targets, local, hover, editable, chassis }, tok, view) {
  const p = placementOf(status);
  if (!p || !view.fitted) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const [w, h] = [cv.width / dpr, cv.height / dpr];
  const c = cv.getContext("2d");
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  const sc = view.scale;
  const P = (x, y) => worldToScreen(view, w, h, x, y);
  const at = (pose, draw) => {
    const [x, y] = P(pose[0], pose[1]);
    c.save();
    c.translate(x, y);
    c.rotate(-pose[2]);
    draw();
    c.restore();
  };
  const label = (text, x, y, color) => {
    c.font = `600 12px ${tok.font}`;
    c.textAlign = "center";
    c.textBaseline = "middle";
    const tw = c.measureText(text).width + 14;
    c.fillStyle = "rgba(13,15,20,0.85)";
    c.fillRect(x - tw / 2, y - 10, tw, 20);
    c.fillStyle = color;
    c.fillText(text, x, y + 0.5);
    c.textBaseline = "alphabetic";
  };
  // once a mission has adopted its own path that one is drawn (map.js), not the preview from before the start
  const check = p.check && p.check.rev === p.rev && !local && !status.case_a_view ? p.check : null;

  if (check?.path?.length > 1) {
    for (const dir of [1, -1]) {
      c.strokeStyle = dir > 0 ? COLOR.stand : COLOR.pallet;
      c.lineWidth = 3;
      c.setLineDash(dir > 0 ? [] : [7, 5]);
      c.beginPath();
      for (let i = 1; i < check.path.length; i += 1) {
        if (check.path[i][2] !== dir) continue;
        c.moveTo(...P(check.path[i - 1][0], check.path[i - 1][1]));
        c.lineTo(...P(check.path[i][0], check.path[i][1]));
      }
      c.stroke();
    }
    c.setLineDash([]);
  }

  const found = (recognitionOf(status)?.candidates ?? []).filter((x) => x.registrable && Array.isArray(x.face_map));
  const guide = recognitionOf(status)?.guide;
  const reg = cameraRegistration(status, targets);
  const raised = placementOf(status)?.pick_height?.now_m > 0; // picked without the camera: no stand for it
  if (editable && !raised && guide?.stand && guide.state !== "ok" && !reg && !found.length && chassis && !local && check?.state !== "bad") {
    at(guide.stand, () => {
      c.strokeStyle = COLOR.stand;
      c.fillStyle = "rgba(59,130,246,0.14)";
      c.lineWidth = 2;
      c.setLineDash([6, 5]);
      const [x0, len] = [-chassis.rear_overhang_m * sc, (chassis.rear_overhang_m + chassis.nose_from_rear_m) * sc];
      c.fillRect(x0, -chassis.half_width_m * sc, len, 2 * chassis.half_width_m * sc);
      c.strokeRect(x0, -chassis.half_width_m * sc, len, 2 * chassis.half_width_m * sc);
      c.setLineDash([]);
    });
    const [sx, sy] = P(guide.stand[0], guide.stand[1]);
    label("여기에 세우면 잘 보입니다", sx, sy + chassis.half_width_m * sc + 16, "#93c5fd");
  }

  const cross = (mx, my) => { // the mark that takes one off the map
    c.fillStyle = "#161a21";
    c.strokeStyle = COLOR.put;
    c.lineWidth = 2;
    c.beginPath();
    c.arc(mx, my, 9, 0, Math.PI * 2);
    c.fill();
    c.stroke();
    c.beginPath();
    for (const k of [1, -1]) { c.moveTo(mx - 3.5, my - 3.5 * k); c.lineTo(mx + 3.5, my + 3.5 * k); }
    c.stroke();
  };
  const items = shownItems(status, targets, local);
  const support = (q, color) => at(q.pose, () => {
    const [d, wd] = [q.depth_m * sc, q.width_m * sc];
    c.fillStyle = "rgba(154,164,178,0.10)";
    c.strokeStyle = color;
    c.lineWidth = 1.5;
    c.setLineDash([2, 3]);
    c.fillRect(-d / 2, -wd / 2, d, wd);
    c.strokeRect(-d / 2, -wd / 2, d, wd);
    c.setLineDash([]);
  });
  for (const stand of standsOf(status)) { // what they stood on, full or empty: the truck keeps off it
    support(stand, COLOR.put);
    const [x] = P(stand.pose[0], stand.pose[1]);
    const [mx, my] = standMark(view, w, h, stand);
    label(`받침 ${(stand.surface_m * 100).toFixed(0)} cm`, x, my + 14, COLOR.put);
    if (editable) cross(mx, my);
  }
  for (const item of ["drop", "pallet"]) {
    const under = supportUnder(status, item, items[item]?.pose);
    if (under) support(under, COLOR[item]);
  }

  for (const put of putDown(status)) { // what earlier missions put down, with the mark that takes it off the map
    const size = sizeOf(p);
    at(put.pose, () => {
      c.fillStyle = "rgba(154,164,178,0.16)";
      c.strokeStyle = COLOR.put;
      c.lineWidth = 2;
      c.fillRect((-size.depth_m / 2) * sc, (-size.width_m / 2) * sc, size.depth_m * sc, size.width_m * sc);
      c.strokeRect((-size.depth_m / 2) * sc, (-size.width_m / 2) * sc, size.depth_m * sc, size.width_m * sc);
    });
    const [x, y] = P(put.pose[0], put.pose[1]);
    const [mx, my] = putMark(view, w, h, put.pose, size);
    label("내려놓은 팔레트", x, y + (y - my) + 14, COLOR.put);
    if (editable) cross(mx, my);
  }

  for (const item of ["drop", "pallet"]) {
    const it = items[item];
    if (!it) continue;
    const bad = check?.state === "bad" && check.item === item;
    const color = bad ? COLOR.bad : it.found ? COLOR.found : COLOR[item];
    const [d, wd] = [it.size.depth_m * sc, it.size.width_m * sc];
    at(it.pose, () => {
      c.globalAlpha = it.moving ? 0.75 : 1;
      c.fillStyle = item === "pallet" ? "rgba(245,165,36,0.22)" : "rgba(96,165,250,0.12)";
      c.strokeStyle = color;
      c.lineWidth = hover?.item === item || it.moving ? 3 : 2;
      c.setLineDash(item === "drop" ? [7, 5] : []);
      c.fillRect(-d / 2, -wd / 2, d, wd);
      c.strokeRect(-d / 2, -wd / 2, d, wd);
      c.setLineDash([]);
      if (item === "pallet") { // the two pockets the forks enter
        c.fillStyle = color;
        for (const s of [-0.25, 0.25]) c.fillRect(-d / 2 - 1, s * wd - wd * 0.09, Math.max(4, d * 0.16), wd * 0.18);
      }
      // arrows on the entry side, pointing the way the forklift drives in
      c.lineWidth = 3;
      c.lineCap = "round";
      c.lineJoin = "round";
      const a = Math.max(5, Math.min(9, 0.09 * sc));
      for (const k of [0, 1]) {
        const x = -d / 2 - 8 - k * (a + 4);
        c.beginPath();
        c.moveTo(x - a, -a);
        c.lineTo(x, 0);
        c.lineTo(x - a, a);
        c.stroke();
      }
    });
    if (editable) {
      const [hx, hy] = P(...handlePoint(it.pose, it.size));
      c.globalAlpha = 1;
      c.fillStyle = hover?.item === item && hover.part === "turn" ? color : "#161a21";
      c.strokeStyle = color;
      c.lineWidth = 2;
      c.beginPath();
      c.arc(hx, hy, 10, 0, Math.PI * 2);
      c.fill();
      c.stroke();
      c.beginPath(); // a turning arrow
      c.arc(hx, hy, 4.5, -0.4, Math.PI * 1.35);
      c.strokeStyle = hover?.item === item && hover.part === "turn" ? "#161a21" : color;
      c.stroke();
    }
    c.globalAlpha = 1;
    const [x, y] = P(it.pose[0], it.pose[1]);
    if (item === "pallet" && found.length && editable && !reg && !local) continue; // the candidates' numbers are there
    const off = (Math.abs(Math.sin(it.pose[2])) * it.size.depth_m + Math.abs(Math.cos(it.pose[2])) * it.size.width_m) / 2;
    const below = Math.sin(it.pose[2]) < -0.5; // entered from the top of the screen: the arrows and handle are there
    if (item === "drop" && items.pallet?.pose === it.pose) continue; // it lies there: the pallet's own label is enough
    label(`${item === "drop" ? "내려놓을 자리" : it.found ? "팔레트 · 카메라 확인됨" : "팔레트"}${it.last ? " · 지난번 자리" : ""}`, x, y + (below ? 1 : -1) * (off * sc + 16), color);
    if (bad && Array.isArray(check.move)) { // which way to move it, from where it was judged
      const [tx, ty] = P(check.pose[0] + check.move[0], check.pose[1] + check.move[1]);
      const ang = Math.atan2(ty - y, tx - x);
      const reach = Math.max(34, Math.hypot(tx - x, ty - y));
      const [ex, ey] = [x + reach * Math.cos(ang), y + reach * Math.sin(ang)];
      c.strokeStyle = COLOR.found;
      c.lineWidth = 4;
      c.beginPath();
      c.moveTo(x, y);
      c.lineTo(ex, ey);
      for (const s of [2.6, -2.6]) {
        c.moveTo(ex, ey);
        c.lineTo(ex + 12 * Math.cos(ang + s), ey + 12 * Math.sin(ang + s));
      }
      c.stroke();
      label(moveText(check.move), ex, ey + 20, COLOR.found);
    }
  }

  if (editable && !reg && !local) {
    const size = sizeOf(p);
    found.forEach((cand, i) => {
      const centre = candidateCentre(cand, size);
      at(centre, () => {
        c.strokeStyle = COLOR.found;
        c.fillStyle = "rgba(52,211,153,0.20)";
        c.lineWidth = cand.suggested ? 3 : 2;
        c.fillRect((-size.depth_m / 2) * sc, (-size.width_m / 2) * sc, size.depth_m * sc, size.width_m * sc);
        c.strokeRect((-size.depth_m / 2) * sc, (-size.width_m / 2) * sc, size.depth_m * sc, size.width_m * sc);
      });
      const [x, y] = P(centre[0], centre[1]);
      label(`${i + 1}번`, x, y, COLOR.found);
    });
  }
}
