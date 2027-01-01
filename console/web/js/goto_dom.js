// Wiring of drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5, D9): the card's buttons, the pick on the
// map, the page's own steps (release, watch, take back) and the drawing. The decisions are goto.js's. Shown only
// while the bridge's state carries `goto` (a --drive-map session).
import { worldToScreen } from "./mapview.js";
import { candidateHit, maybeHere, gotoActions, gotoCard, gotoDrawing, gotoOf, gotoPose, markCard, MIDDLE_M, newGoalId, palletDrawing, palletFromGesture, pickAgain, pickFromGesture, pickOpen, pickValid, placeDeniable, placeFromGesture, placeMode, placeNumbers, TRUCK, WATCH_MS } from "./goto.js";

const RESUME_SAY_MS = 3000; // how long a press on [이어 가기] is said again: far under the 10 s that ask for one
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);

// mapShown(): the drive map is what the page draws now (the site map of this goto's map id, in the map frame)
export function bindGoto(m, { clientId = null, req, send, pressStop, askLease, log, mapShown = () => false }) {
  const s = { pick: null, last: null, sent: null, sentEpoch: null, done: {}, pending: false, picking: true, press: null,
    shown: null, dropped: false, noneRight: false, askedGo: false, resume: null }; // the truck's place: being dragged, "not where it is drawn", [이동] came first
  // [팔레트 찍기]: on (the map's presses mark), the press under way {from, xy, mapId, pallet, lost}, the pallet marked {pallet, mapId},
  // the last press let go without a drag. The mark stays through goals, STOP and a new session until [팔레트 지우기], a new
  // mark or another map.
  const k = { on: false, press: null, mark: null, short: false };
  const g = () => gotoOf(m.session.state);
  const epoch = () => m.session.generations?.session_epoch ?? null;
  // the goal this tab set, though the page was loaded again since: it watches it on
  const mine = () => {
    const goal = g()?.goal;
    if (goal?.handed && clientId && [goal.setter, goal.watcher].includes(clientId) && sent() !== goal.goal_id) watchOn(goal);
  };
  // the lease is taken back at the end by the page (or the pallet script) that set the goal, never by one that only
  // pressed [이어 가기]: both would ask for it at once
  const watchOn = (goal) => {
    [s.sent, s.sentEpoch, s.done] = [goal.goal_id, epoch(), goal.setter === clientId ? { released: goal.goal_id } : {}];
  };
  // a goal of an earlier session (a restarted bridge) is nobody's now
  const sent = () => (s.sent && s.sentEpoch === epoch() ? s.sent : null);
  // a spot picked on another session, another map or the odometry frame is dropped (Codex E r2 P1-3)
  const pick = () => {
    const again = pickAgain(g(), s.last);
    if (again) [s.pick, s.last] = [s.pick ?? again, null]; // ended short of it: one press goes there again
    if (s.pick && !pickValid(s.pick, { epoch: epoch(), mapId: g()?.map_id ?? null, mapShown: mapShown() })) s.pick = null;
    return s.pick;
  };
  const mapId = () => g()?.map_id ?? null;
  const mark = () => {
    if (k.mark && g() && k.mark.mapId !== mapId()) {
      k.mark = null;
      log("지도가 바뀌어 찍은 팔레트를 지웠습니다", "warn");
    }
    return k.mark;
  };
  // the press under way is good on the map it began on only, checked at every frame too: a held finger sends no event
  const pressing = () => {
    if (k.press && (!k.on || k.press.mapId !== mapId() || !mapShown())) k.press.lost = true;
    return Boolean(k.press && !k.press.lost);
  };
  const palletDrawn = () => (pressing() ? k.press.pallet : mark()?.pallet ?? null); // on the map: the one being dragged first
  const mode = () => {
    if (!placeDeniable(g())) s.noneRight = s.askedGo = false; // said of the places drawn then
    return placeMode(g(), { noneRight: s.noneRight });
  };
  const card = () => {
    mode();
    return gotoCard(g(), { hasLease: m.session.hasLease, pick: pick(), sent: sent(), pending: s.pending, marking: k.on,
      noneRight: s.noneRight, askedGo: s.askedGo });
  };

  function go() {
    const v = g();
    const p = pick();
    if (!v || !p || s.pending || !pickOpen(v)) return;
    if (mode() === "choose") { // which of the places first; the picked spot is kept for the next [이동]
      if (k.on) dropPress();
      [s.askedGo, k.on, s.picking] = [true, false, true]; // the next press chooses: not a pallet's, not the map's moving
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
  // [이어 가기]: this page watches the truck from now on, whoever set the goal. No lease is needed: the goto client has it
  function resume() {
    const goal = g()?.goal;
    if (!goal?.waiting?.press) return;
    watchOn(goal);
    s.resume = { goalId: goal.goal_id, until: performance.now() + RESUME_SAY_MS };
    watch(goal);
    log("이어 가기를 보냈습니다 · 이 화면이 지켜봅니다");
  }
  // the bridge keeps only the newest watch of a connection: the press is said again with each until the state shows it taken
  const watch = (goal) => {
    if (s.resume && (s.resume.goalId !== goal?.goal_id || !goal.waiting?.press || performance.now() > s.resume.until)) s.resume = null;
    send({ t: "goto_watch", session_epoch: epoch(), goal_id: sent(), ...(s.resume ? { resume: true } : {}) });
  };
  // the truck's own place, shown or chosen (D8): sent on the release, no second press
  function sendPlace(pose, choose, sure = false) {
    if (s.pending) return;
    s.pending = true;
    req("goto_place", { place_id: newGoalId(performance.now()), pose, choose, ...(sure ? { sure } : {}) }).then((r) => {
      if (r?.t === "ack") log(choose ? "차가 있는 자리를 골랐습니다" : "차가 있는 자리를 보냈습니다 · 그 둘레에서 위치를 맞추는 중");
    }).finally(() => { s.pending = false; });
  }
  // what a press means changes: the one under way is dropped -- nothing sent, picked or marked, and still no click on the map
  const dropPress = () => {
    s.dropped = Boolean(s.press || k.press || s.dropped);
    if (s.press && !s.press.what) s.pick = s.press.was; // the spot picked before this drag
    [s.press, s.shown, k.press] = [null, null, null];
  };
  let saw = null;
  $("goto-buttons").addEventListener("pointerdown", () => { saw = maybeHere(g())?.at ?? null; });
  $("goto-buttons").addEventListener("keydown", () => { saw = null; });
  $("goto-buttons").addEventListener("click", (e) => {
    const kind = e.target?.dataset?.goto;
    if (kind === "go") go();
    else if (kind === "confirm") confirm();
    else if (kind === "resume") resume();
    else if (kind === "it-is-here") {
      const at = saw ?? maybeHere(g())?.at; // what was drawn when the press began
      if (at) sendPlace(at, false, true);
    }
    else if (kind === "none-right") {
      dropPress();
      s.noneRight = !s.noneRight; // pressed again: taken back
      if (s.noneRight) [k.on, s.picking] = [false, true]; // the next press says where the truck is, not a pallet's
    }
    else if (kind === "cancel") pressStop("goto_cancel"); // plan D5: [취소] is a STOP, no lease needed
    e.target?.blur?.();
  });
  $("goto-pickmode").addEventListener("click", (e) => {
    dropPress();
    s.picking = k.on ? true : !s.picking; // from the pallet's mode it goes back to picking the spot
    [k.on, k.short] = [false, false];
    e.target?.blur?.();
  });
  $("goto-markmode").addEventListener("click", (e) => {
    dropPress();
    [k.on, k.short] = [!k.on, false];
    e.target?.blur?.();
  });
  $("goto-mark-clear").addEventListener("click", (e) => {
    [k.press, k.mark, k.short] = [null, null, false];
    e.target?.blur?.();
  });
  $("goto-mark-copy").addEventListener("click", (e) => {
    const text = $("goto-mark-args").textContent;
    e.target?.blur?.();
    // no clipboard outside a secure page: the text itself is selected whole by a click
    Promise.resolve().then(() => navigator.clipboard.writeText(text)).then(() => log(`복사했습니다: ${text}`),
      () => log("복사하지 못했습니다 · 글을 눌러 직접 복사하세요", "warn"));
  });

  // the page's own steps, on a timer of their own (a background tab still keeps the watch going at its slowed rate)
  setInterval(() => {
    const v = g();
    if (!v) return;
    mine();
    const a = gotoActions(v, { hasLease: m.session.hasLease, sent: sent(), done: s.done });
    if (a.watch) watch(v.goal);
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
  // a pallet's press: kept to the map it began on, taken only when it was dragged; a cancelled one leaves the last mark.
  // On a narrow page the map is below the cards and moves when one grows: this one stays as it was until the press is let
  // go, and the drag is measured on the window, not on the canvas (the truck's own warnings come at any time).
  const onWindow = ({ x, y }) => {
    const rc = $("map").getBoundingClientRect();
    return { x: x + rc.left, y: y + rc.top };
  };
  const marking = {
    down(at, w, h) {
      const p = pickFromGesture(m.view, w, h, at, at);
      if (!p) return false;
      k.press = { from: onWindow(at), xy: p.xy, mapId: mapId(), pallet: null, lost: false };
      return true;
    },
    move(at) {
      if (pressing()) k.press.pallet = palletFromGesture(k.press.xy, k.press.from, onWindow(at));
      return true;
    },
    up(at, { cancelled }) {
      if (at && !cancelled) marking.move(at);
      const p = k.press;
      k.press = null;
      if (cancelled || p.lost || !p.pallet) return true;
      k.short = p.pallet[2] === null;
      if (!k.short) k.mark = { pallet: p.pallet, mapId: p.mapId };
      return true;
    },
  };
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
      s.dropped = false;
      if (g() && k.on && mapShown()) return marking.down(at, w, h); // the button says what a press is: a pallet's, before the truck's place
      if (place.down(at, w, h)) return true;
      if (!picking()) return false;
      // the session and map the press began on: a gesture that outlives them is cancelled (Codex E r3 P2-6)
      s.press = { ...at, epoch: epoch(), mapId: g()?.map_id ?? null, was: s.pick };
      return true;
    },
    move(at, w, h) {
      if (k.press) return marking.move(at);
      if (!s.press) return s.dropped;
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
      if (k.press) return marking.up(at, { cancelled });
      if (!s.press) {
        const was = s.dropped;
        s.dropped = false;
        return was;
      }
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
    modeButton.setAttribute("aria-pressed", String(s.picking && !k.on));
    modeButton.textContent = k.on ? (mode() ? "차 자리 찍기로" : "갈 곳 찍기로")
      : !s.picking ? "지금 끌면 지도가 움직임 · 누르면 찍기로"
      : mode() === "show" ? "지금 끌면 차 자리 찍기 · 누르면 지도 옮기기로" : "지금 끌면 목표 찍기 · 누르면 지도 옮기기로";
    modeButton.hidden = !pickOpen(g()) && !mode();
    renderMark();
  }

  const setText = (el, text) => { if (el.textContent !== text) el.textContent = text; }; // else a selection is lost
  function renderMark() {
    const mode = $("goto-markmode");
    mode.setAttribute("aria-pressed", String(k.on));
    setText(mode, k.on ? "팔레트 찍기 끝" : mark() ? "팔레트 다시 찍기" : "팔레트 찍기");
    const c = markCard(g(), { marking: k.on, pallet: mark()?.pallet ?? null, short: k.short, hasLease: m.session.hasLease });
    $("goto-mark").hidden = !c.visible;
    if (!c.visible) return;
    setText($("goto-mark-lines"), c.lines.join("\n"));
    const warn = $("goto-mark-warning");
    warn.hidden = !c.warning;
    setText(warn, c.warning ?? "");
    $("goto-mark-numbers").hidden = $("goto-mark-args").hidden = $("goto-mark-buttons").hidden = !c.args;
    setText($("goto-mark-numbers"), c.numbers ?? "");
    setText($("goto-mark-args"), c.args ?? "");
  }

  return { pointer, render, top: () => card().top, drawing: () => {
    const d = gotoDrawing(g(), pick(), { shown: s.shown ?? maybeHere(g())?.at ?? null, noneRight: s.noneRight });
    const pallet = palletDrawn();
    return d && { ...d, pallet: mapShown() ? palletDrawing(pallet) : null }; // map coordinates: on that map only
  }, visible: () => Boolean(g()),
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
  const COLOR = { zone: "#9aa4b2", pick: "#f5a524", target: "#34d399", path: "#3b82f6", pallet: "#22d3ee", truck: "#e879f9" };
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
  if (d.pallet) drawPallet(c, d.pallet, P, COLOR.pallet, tok);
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

// A marked pallet: its box, the face the forks go in by drawn thick, the truck's outline where it is to stand (dashed)
// and the arrow from the lens there to the face.
function drawPallet(c, p, P, color, tok) {
  const [x, y] = P(...p.at);
  c.strokeStyle = c.fillStyle = color;
  if (!p.box) {
    c.beginPath();
    c.arc(x, y, 5, 0, 2 * Math.PI);
    c.fill();
    return;
  }
  const line = (pts, width, close = false) => {
    c.lineWidth = width;
    c.beginPath();
    pts.forEach((q, i) => (i ? c.lineTo(...P(...q)) : c.moveTo(...P(...q))));
    if (close) c.closePath();
  };
  c.setLineDash([6, 4]);
  line(p.stand, 1.5, true);
  c.stroke();
  c.setLineDash([]);
  line(p.box, 1.5, true);
  c.globalAlpha = 0.25;
  c.fill();
  c.globalAlpha = 1;
  c.stroke();
  line(p.face, 4);
  c.stroke();
  line([p.lens, p.at], 1.5);
  c.stroke();
  const [cos, sin] = [Math.cos(p.yaw), -Math.sin(p.yaw)]; // the screen's y grows down
  c.beginPath();
  c.moveTo(x, y);
  c.lineTo(x - 11 * cos - 5 * sin, y - 11 * sin + 5 * cos);
  c.lineTo(x - 11 * cos + 5 * sin, y - 11 * sin - 5 * cos);
  c.fill();
  const centre = (pts) => P(...[0, 1].map((i) => pts.reduce((sum, q) => sum + q[i], 0) / pts.length));
  c.font = `600 12px ${tok.font}`;
  c.textAlign = "center";
  c.textBaseline = "middle";
  // beside each, off the arrow: to the side of the way in that is up on the screen
  for (const [text, pts, off] of [["팔레트", p.box, 0.4], ["설 자리", p.stand, 0.55]]) {
    const at = centre(pts);
    const px = Math.hypot(P(1, 0)[0] - P(0, 0)[0]) * off + 12;
    const up = cos >= 0 ? 1 : -1;
    const [tx, ty] = [at[0] + px * sin * up, at[1] - px * cos * up];
    const tw = c.measureText(text).width + 10;
    c.fillStyle = "rgba(13,15,20,0.85)";
    c.fillRect(tx - tw / 2, ty - 9, tw, 18);
    c.fillStyle = color;
    c.fillText(text, tx, ty + 0.5);
  }
  c.textAlign = "left";
  c.textBaseline = "alphabetic";
}
