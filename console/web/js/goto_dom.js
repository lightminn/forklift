// Wiring of drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5, D9): the card's buttons, the pick on the
// map, the page's own steps (release, watch, take back) and the drawing. The decisions are goto.js's. Shown only
// while the bridge's state carries `goto` (a --drive-map session).
import { worldToScreen } from "./mapview.js";
import { candidateHit, gotoActions, gotoCard, gotoDrawing, gotoOf, gotoPose, MIDDLE_M, newGoalId, pickAgain, pickFromGesture, pickOpen, pickValid, placeDeniable, placeFromGesture, placeMode, placeNumbers, TRUCK, WATCH_MS } from "./goto.js";

const $ = (id) => document.getElementById(id);
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);

// mapShown(): the drive map is what the page draws now (the site map of this goto's map id, in the map frame)
export function bindGoto(m, { req, send, pressStop, askLease, log, mapShown = () => false }) {
  const s = { pick: null, last: null, sent: null, sentEpoch: null, done: {}, pending: false, picking: true, press: null,
    shown: null, noneRight: false, askedGo: false }; // the truck's place: being dragged, "not where it is drawn", [이동] came first
  const g = () => gotoOf(m.session.state);
  const epoch = () => m.session.generations?.session_epoch ?? null;
  // a goal of an earlier session (a restarted bridge) is nobody's now
  const sent = () => (s.sent && s.sentEpoch === epoch() ? s.sent : null);
  // a spot picked on another session, another map or the odometry frame is dropped (Codex E r2 P1-3)
  const pick = () => {
    const again = pickAgain(g(), s.last);
    if (again) [s.pick, s.last] = [s.pick ?? again, null]; // ended short of it: one press goes there again
    if (s.pick && !pickValid(s.pick, { epoch: epoch(), mapId: g()?.map_id ?? null, mapShown: mapShown() })) s.pick = null;
    return s.pick;
  };
  const mode = () => {
    if (!placeDeniable(g())) s.noneRight = s.askedGo = false; // said of the places drawn then
    return placeMode(g(), { noneRight: s.noneRight });
  };
  const card = () => {
    mode();
    return gotoCard(g(), { hasLease: m.session.hasLease, pick: pick(), sent: sent(), pending: s.pending, noneRight: s.noneRight, askedGo: s.askedGo });
  };

  function go() {
    const v = g();
    const p = pick();
    if (!v || !p || s.pending || !pickOpen(v)) return;
    if (mode() === "choose") { // which of the places first; the picked spot is kept for the next [이동]
      s.askedGo = true;
      log("지도에 표시된 자리 가운데 차가 실제로 있는 곳을 먼저 누르세요", "warn");
      return;
    }
    const goalId = newGoalId(performance.now());
    s.pending = true;
    req("goto_set", { goal_id: goalId, goal: p.xy, yaw: p.yaw }).then((r) => {
      if (r?.t === "ack") {
        [s.sent, s.sentEpoch, s.done, s.pick] = [goalId, epoch(), {}, null];
        s.last = { goalId, pick: p };
        log("이동 목표를 보냈습니다 · 갈 자리를 찾는 중");
      }
    }).finally(() => { s.pending = false; });
  }
  function confirm() {
    const goal = g()?.goal;
    const snap = g()?.snap;
    if (!goal || goal.goal_id !== sent() || !snap?.pose || snap.goal_id !== goal.goal_id || s.pending) return;
    s.pending = true;
    // the confirm names the moved spot this page showed: a snap that changed meanwhile confirms nothing (Codex BC r1)
    req("goto_set", { goal_id: goal.goal_id, goal: goal.goal, yaw: goal.yaw, confirm: true, snap_pose: snap.pose })
      .finally(() => { s.pending = false; });
  }
  // the truck's own place, shown or chosen (D8): sent on the release, no second press
  function sendPlace(pose, choose) {
    if (s.pending) return;
    s.pending = true;
    req("goto_place", { place_id: newGoalId(performance.now()), pose, choose }).then((r) => {
      if (r?.t === "ack") log(choose ? "차가 있는 자리를 골랐습니다" : "차가 있는 자리를 보냈습니다 · 그 둘레에서 위치를 맞추는 중");
    }).finally(() => { s.pending = false; });
  }
  $("goto-buttons").addEventListener("click", (e) => {
    const kind = e.target?.dataset?.goto;
    if (kind === "go") go();
    else if (kind === "confirm") confirm();
    else if (kind === "none-right") s.noneRight = !s.noneRight; // pressed again: taken back
    else if (kind === "cancel") pressStop("goto_cancel"); // plan D5: [취소] is a STOP, no lease needed
    e.target?.blur?.();
  });
  $("goto-pickmode").addEventListener("click", (e) => {
    s.picking = !s.picking;
    e.target?.blur?.();
  });

  // the page's own steps, on a timer of their own (a background tab still keeps the watch going at its slowed rate)
  setInterval(() => {
    const v = g();
    if (!v) return;
    const a = gotoActions(v, { hasLease: m.session.hasLease, sent: sent(), done: s.done });
    if (a.watch) send({ t: "goto_watch", session_epoch: epoch(), goal_id: sent() });
    if (a.release) {
      s.done.released = sent();
      req("lease_release", { handoff: "goto" }).then((r) => {
        if (r?.t === "ack") log("차에 넘겼습니다 · 자동으로 갑니다 · 멈추려면 Esc·STOP·[취소]");
        else s.done.released = null; // not given over: tried again on the next tick while the bridge allows it
      });
    }
    if (a.reclaim) {
      s.done.reclaimed = sent();
      askLease();
    }
  }, WATCH_MS);

  // ------------------------------------------------------------ the map: a press picks, a drag sets the heading
  const picking = () => Boolean(g() && s.picking && pickOpen(g()) && mapShown());
  // a press that says where the truck is: its own place dragged to its front, or one of the drawn places
  const place = {
    down(at, w, h) {
      if (!s.picking || !mapShown()) return false;
      const what = mode();
      const c = g()?.localize?.candidates;
      const hit = what === "choose" ? candidateHit(m.view, w, h, c, at) : null;
      if (what !== "show" && hit === null) return false;
      s.press = { ...at, epoch: epoch(), mapId: g()?.map_id ?? null, what, pose: hit === null ? null : c[hit] };
      return true;
    },
    move(at, w, h) {
      if (s.press.epoch !== epoch() || s.press.mapId !== (g()?.map_id ?? null) || mode() !== s.press.what) {
        s.press = s.shown = null; // found, lost or another session meanwhile: nothing is sent
      } else if (s.press.what === "show") s.shown = placeFromGesture(m.view, w, h, s.press, at);
    },
    up(at, w, h, cancelled) {
      if (at && !cancelled) place.move(at, w, h);
      const [p, shown] = [s.press, s.shown];
      s.press = s.shown = null;
      if (!p || cancelled || !at) return;
      if (p.what === "choose") {
        if (candidateHit(m.view, w, h, [p.pose], at) === 0) sendPlace(p.pose, true);
      } else if (shown) sendPlace(shown, false);
      else log("누른 채 차 앞쪽으로 끌어야 차가 보는 방향을 압니다", "warn");
    },
  };
  const pointer = {
    down(at, w, h) {
      if (place.down(at, w, h)) return true;
      if (!picking()) return false;
      // the session and map the press began on: a gesture that outlives them is cancelled (Codex E r3 P2-6)
      s.press = { ...at, epoch: epoch(), mapId: g()?.map_id ?? null };
      return true;
    },
    move(at, w, h) {
      if (!s.press) return false;
      if (s.press.what) {
        place.move(at, w, h);
        return true;
      }
      if (s.press.epoch !== epoch() || s.press.mapId !== (g()?.map_id ?? null) || !picking()) {
        s.press = null;
        s.pick = null;
        return true;
      }
      const p = pickFromGesture(m.view, w, h, s.press, at);
      if (p) s.pick = { ...p, epoch: s.press.epoch, mapId: s.press.mapId };
      return true;
    },
    up(at, w, h, { cancelled }) {
      if (!s.press) return false;
      if (s.press.what) {
        place.up(at, w, h, cancelled);
        return true;
      }
      if (cancelled) s.pick = null; // a cancelled gesture picks nothing (Codex E r2 P1-3)
      else if (at) pointer.move(at, w, h);
      s.press = null;
      return true;
    },
  };
  document.addEventListener("keydown", (ev) => { if (ev.key === "Escape") s.pick = s.press = s.shown = null; });

  function render() {
    const c = card();
    $("goto").hidden = !c.visible;
    if (!c.visible) return;
    const chip = $("goto-state");
    chip.textContent = c.chip[1];
    chip.className = `chip ${c.chip[0]}`;
    const top = $("goto-top");
    top.hidden = !c.top;
    top.textContent = c.top ?? "";
    const warn = $("goto-warning");
    warn.hidden = !c.warning;
    warn.textContent = c.warning ?? "";
    $("goto-lines").textContent = c.lines.join(" · ");
    const key = JSON.stringify(c.buttons);
    const box = $("goto-buttons");
    if (box.dataset.key !== key) {
      box.dataset.key = key;
      box.innerHTML = c.buttons.map((b) => `<button class="btn${b.kind === "cancel" ? " danger" : ""}" type="button" data-goto="${esc(b.kind)}"`
        + `${b.enabled ? "" : " disabled"}>${esc(b.label)}</button>`).join("");
    }
    const modeButton = $("goto-pickmode");
    modeButton.setAttribute("aria-pressed", String(s.picking));
    modeButton.textContent = !s.picking ? "지금 끌면 지도가 움직임 · 누르면 찍기로"
      : mode() === "show" ? "지금 끌면 차 자리 찍기 · 누르면 지도 옮기기로" : "지금 끌면 목표 찍기 · 누르면 지도 옮기기로";
    modeButton.hidden = !pickOpen(g()) && !mode();
  }

  return { pointer, render, top: () => card().top, drawing: () => gotoDrawing(g(), pick(), { shown: s.shown, noneRight: s.noneRight }), visible: () => Boolean(g()),
           pose: () => gotoPose(g()) };
}

// Drawn after drawMap on the same canvas and view: the zone, the picked spot, the clicked spot and the snapped one, the
// path, the remaining distance by the target. Display only.
export function drawGoto(cv, d, tok, view) {
  if (!d || !view.fitted) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const [w, h] = [cv.width / dpr, cv.height / dpr];
  const c = cv.getContext("2d");
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  const P = (x, y) => worldToScreen(view, w, h, x, y);
  const COLOR = { zone: "#9aa4b2", pick: "#f5a524", target: "#34d399", path: "#3b82f6", truck: "#e879f9" };
  if (d.zone) {
    const [x0, x1, y0, y1] = d.zone;
    const [a, b] = [P(x0, y1), P(x1, y0)];
    c.strokeStyle = COLOR.zone;
    c.lineWidth = 1;
    c.setLineDash([4, 4]);
    c.strokeRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
    c.setLineDash([]);
  }
  if (d.path) {
    c.strokeStyle = COLOR.path;
    c.lineWidth = 3;
    c.beginPath();
    d.path.forEach(([x, y], i) => (i ? c.lineTo(...P(x, y)) : c.moveTo(...P(x, y))));
    c.stroke();
  }
  const mark = (xy, yaw, color, ring) => {
    const [x, y] = P(xy[0], xy[1]);
    c.strokeStyle = color;
    c.fillStyle = color;
    c.lineWidth = 2.5;
    c.beginPath();
    c.arc(x, y, ring ? 9 : 6, 0, 2 * Math.PI);
    if (ring) c.stroke();
    else c.fill();
    if (Number.isFinite(yaw)) {
      const len = 34;
      const [ex, ey] = [x + len * Math.cos(yaw), y - len * Math.sin(yaw)];
      c.beginPath();
      c.moveTo(x, y);
      c.lineTo(ex, ey);
      c.stroke();
      c.beginPath();
      c.arc(ex, ey, 3.5, 0, 2 * Math.PI);
      c.fill();
    }
  };
  // where the truck may be (D8): each place its look fits as an outline numbered as counted, its front marked
  const truck = ([px, py, yaw], label, at) => {
    const corners = [[TRUCK.front, TRUCK.half], [TRUCK.front, -TRUCK.half], [-TRUCK.rear, -TRUCK.half], [-TRUCK.rear, TRUCK.half]]
      .map(([a, b]) => P(px + a * Math.cos(yaw) - b * Math.sin(yaw), py + a * Math.sin(yaw) + b * Math.cos(yaw)));
    c.strokeStyle = COLOR.truck;
    c.lineWidth = 2.5;
    c.beginPath();
    corners.forEach((q, i) => (i ? c.lineTo(...q) : c.moveTo(...q)));
    c.closePath();
    c.stroke();
    // a place's number where a press is measured from (candidateHit); a shown place's ring where it was pressed
    mark(at, yaw, COLOR.truck, true);
    if (!label) return;
    const [x, y] = P(...at);
    c.fillStyle = COLOR.truck;
    c.font = `700 13px ${tok.font}`;
    c.textAlign = "center";
    c.textBaseline = "middle";
    c.fillText(label, x, y + 0.5);
    c.textBaseline = "alphabetic";
  };
  const numbers = placeNumbers(d.candidates);
  d.candidates.forEach((p, i) => truck(p, String(i + 1), numbers[i]));
  if (d.shown) truck(d.shown, null, [d.shown[0] + MIDDLE_M * Math.cos(d.shown[2]), d.shown[1] + MIDDLE_M * Math.sin(d.shown[2])]);
  if (d.pick) mark(d.pick.xy, d.pick.yaw, COLOR.pick, false);
  if (d.clicked && (d.moved || !d.target)) mark(d.clicked.xy, d.clicked.yaw, COLOR.pick, true);
  if (d.target) {
    mark(d.target, d.target[2], COLOR.target, false);
    if (d.remaining !== null) {
      const [x, y] = P(d.target[0], d.target[1]);
      const text = `남은 ${d.remaining >= 1 ? `${d.remaining.toFixed(1)} m` : `${Math.round(d.remaining * 100)} cm`}`;
      c.font = `600 12px ${tok.font}`;
      c.textAlign = "left";
      c.textBaseline = "middle";
      const tw = c.measureText(text).width + 12;
      c.fillStyle = "rgba(13,15,20,0.85)";
      c.fillRect(x + 12, y - 10, tw, 20);
      c.fillStyle = COLOR.target;
      c.fillText(text, x + 18, y + 0.5);
      c.textBaseline = "alphabetic";
    }
  }
}
